// closure_gates DIR TRUTH_CSV ESTIMATE_CSV OUT_PREFIX [key=value ...]: the loop closures the lidar set's estimate
// would propose over a record, registered and measured against the truth, before any estimator code (roadmap item
// 41, the lidar set; the way (1) of its verdict: a revisit proposed by the estimate, registered scan to submap, gated
// on the registration's own figures, on the agreement of several old keyframes and on the innovation).
//
// DIR is a record with scans.bin (tools/lio/extract_bag.py or extract_stack_bag.py: the scans in the body frame,
// forward-right-down), TRUTH_CSV the flight's gz_pose.csv, ESTIMATE_CSV the estimate the flight flew by: a run's
// lio_estimate.csv (t_s, x, y, z, yaw: the map's east-north-up, the map being the world's) or a replay of
// tools/lio/replay_lio.cpp (stamp_ns, x, y, z north-east-down from the start, ..., yaw in the 16th column). A run's
// estimate is laid on the truth by the first scan's position alone (the frames are the world's; the heading's
// convention is the one that agrees with the truth's at the first scan); a replay's by the first scan's pose (a shift
// and a turn about the vertical). A scan's attitude is the estimate's heading with the truth's roll and pitch (the
// estimator's level is the autopilot's, K45).
//
// Keyframes every kf_m (1.0) of the estimate's path. For each keyframe B the candidates are the old keyframes A at
// least age_s (30) and path_m (20) of path before it whose estimated place lies within the drift's bound of B's:
// margin_m (2.0) plus slope (0.002, 2 m a kilometre: the measured slope of K93, 0.2 to 0.9 m a kilometre, with the
// rest as margin) times the path between them; the nearest `candidates` (3) by the estimate, spread_kf (5)
// keyframes of path apart. B's scan is registered
// against a submap around A built as the estimator builds its own (the keyframes before A 0.5 m apart, forty at
// most, at their estimated poses), from B's estimated pose: the innovation is how far the registration moved it,
// and the closure's error is how far the registered relation of B to A lies from the truth's relation.
// Beside them, `stress` (1000) pairs of places at least 10 m apart by the truth registered as if B stood where A's
// estimate does: what a gate must refuse when the estimate is that far off.
//
// Output: OUT_PREFIX.pairs.csv (one line a registration: kind, B's and A's stamps, the true and the estimated
// distance between them, the bound, converged, matched fraction, residual, information per point, the innovation's
// translation and turn, the closure's error, the registered pose, the group of registrations that must agree (a
// keyframe's candidates, or a stress pair's two), the distance the registration claims from A, the matched points),
// OUT_PREFIX.keyframes.csv (one line a keyframe: stamp, path, the
// nearest old keyframe by the truth meeting the age and path rules, and its distance: a true revisit within 1 m).
// The registrations run on `threads`; the log says when it started, the total and, every five hundred, the count
// done. Built by tools/lio/build_closure_gates.sh.
#include "drone_city_nav/lidar_inertial_odometry.hpp"
#include "drone_city_nav/point_plane_map_3d.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <map>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
using namespace drone_city_nav;
struct Pose { double t; Eigen::Vector3d p; Eigen::Quaterniond q; };
struct Scan { long long stamp; std::vector<Eigen::Vector3d> points; Pose truth; Eigen::Vector3d estimate; double yaw; Eigen::Quaterniond rotation; double path; };
struct Task { int kind; std::size_t b, a; double bound; std::size_t group; std::size_t prior; };
struct Result { int kind; long long b, a; double apart, estimated, bound; bool converged; double matched, residual, information, innovation_m, innovation_deg, error_m; Eigen::Vector3d registered; double registered_yaw; std::size_t group; double claimed_m, points; };
static double yawOf(const Eigen::Quaterniond& q) { const Eigen::Matrix3d r = q.toRotationMatrix(); return std::atan2(r(1, 0), r(0, 0)); }
// One point a cell: the cell's centroid, as the estimator thins a scan (coarser until it fits its point budget).
static std::vector<Eigen::Vector3d> thin(const std::vector<Eigen::Vector3d>& points, const LidarInertialOdometryConfig& config) {
  double voxel = config.scan_voxel_m;
  for (;;) {
    struct Cell { Eigen::Vector3d sum{Eigen::Vector3d::Zero()}; std::size_t count{0U}; };
    std::unordered_map<long long, Cell> cells;
    for (const Eigen::Vector3d& p : points) {
      const double range = p.norm();
      if (!p.allFinite() || range < config.minimum_range_m || range > config.maximum_range_m) continue;
      const long long x = static_cast<long long>(std::floor(p.x() / voxel)), y = static_cast<long long>(std::floor(p.y() / voxel)), z = static_cast<long long>(std::floor(p.z() / voxel));
      Cell& cell = cells[((x & 0x1FFFFF) << 42) | ((y & 0x1FFFFF) << 21) | (z & 0x1FFFFF)];
      cell.sum += p; ++cell.count;
    }
    if (config.maximum_scan_points == 0U || cells.size() <= config.maximum_scan_points) {
      std::vector<std::pair<long long, Eigen::Vector3d>> ordered;
      for (auto& [key, cell] : cells) ordered.emplace_back(key, cell.sum / static_cast<double>(cell.count));
      std::sort(ordered.begin(), ordered.end(), [](const auto& l, const auto& r) { return l.first < r.first; });
      std::vector<Eigen::Vector3d> out; out.reserve(ordered.size());
      for (auto& [key, point] : ordered) out.push_back(point);
      return out;
    }
    voxel *= 1.25;
  }
}
template <class T> static const T& at(const std::vector<T>& v, double t, std::size_t& next) {
  while (next + 1 < v.size() && v[next + 1].t <= t) ++next;
  return v[next];
}
int main(int argc, char** argv) {
  if (argc < 5) { std::fprintf(stderr, "closure_gates DIR TRUTH_CSV ESTIMATE_CSV OUT_PREFIX [kf_m= age_s= path_m= margin_m= slope= candidates= stress= seed= threads=]\n"); return 2; }
  const std::string dir = argv[1], truth_path = argv[2], estimate_path = argv[3], out = argv[4];
  std::map<std::string, std::string> opt{{"kf_m", "1.0"}, {"age_s", "30"}, {"path_m", "20"}, {"margin_m", "2.0"}, {"slope", "0.002"}, {"candidates", "3"}, {"spread_kf", "5"}, {"stress", "1000"}, {"seed", "1"}, {"threads", std::to_string(std::max(1U, std::thread::hardware_concurrency()))}};
  for (int i = 5; i < argc; ++i) { const std::string kv = argv[i]; const auto eq = kv.find('='); opt[kv.substr(0, eq)] = kv.substr(eq + 1); }
  const auto number = [&](const char* key) { return std::atof(opt[key].c_str()); };
  const LidarInertialOdometryConfig config;
  Eigen::Matrix3d enu_to_ned; enu_to_ned << 0, 1, 0, 1, 0, 0, 0, 0, -1;
  // The truth (stamp_s, x, y, z, qw, qx, qy, qz: east-north-up, the body forward-left-up) as north-east-down, the body forward-right-down.
  std::vector<Pose> truth;
  { std::FILE* f = std::fopen(truth_path.c_str(), "r"); double t, x, y, z, qw, qx, qy, qz;
    const Eigen::Matrix3d frd_to_flu = Eigen::Vector3d{1.0, -1.0, -1.0}.asDiagonal();
    while (f && std::fscanf(f, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf%*[^\n]", &t, &x, &y, &z, &qw, &qx, &qy, &qz) == 8)
      truth.push_back({t, enu_to_ned * Eigen::Vector3d{x, y, z}, Eigen::Quaterniond{enu_to_ned * Eigen::Quaterniond{qw, qx, qy, qz}.toRotationMatrix() * frd_to_flu}});
    if (f) std::fclose(f); }
  // The estimate as north-east-down with its heading.
  struct Estimate { double t; Eigen::Vector3d p; double yaw; };
  std::vector<Estimate> estimate;
  bool world_frame = false;
  { std::FILE* f = std::fopen(estimate_path.c_str(), "r"); char line[4096];
    while (f && std::fgets(line, sizeof line, f)) {
      std::vector<double> v; char* cursor = line;
      for (char* end = nullptr;; cursor = end + (*end == ',' ? 1 : 0)) { const double value = std::strtod(cursor, &end); if (end == cursor) break; v.push_back(value); if (*end != ',') break; }
      if (v.size() >= 16 && v[0] > 1.0e6) estimate.push_back({v[0] * 1e-9, {v[1], v[2], v[3]}, v[15]});
      else if (v.size() >= 5 && v[0] < 1.0e6) { estimate.push_back({v[0], enu_to_ned * Eigen::Vector3d{v[1], v[2], v[3]}, v[4]}); world_frame = true; }
    }
    if (f) std::fclose(f); }
  if (truth.empty() || estimate.size() < 10U) { std::fprintf(stderr, "no truth or no estimate\n"); return 1; }
  std::vector<Scan> scans;
  { std::FILE* f = std::fopen((dir + "/scans.bin").c_str(), "rb"); long long stamp; unsigned n; std::vector<float> buffer; std::size_t next_truth = 0, next_estimate = 0;
    while (f && std::fread(&stamp, sizeof stamp, 1, f) == 1 && std::fread(&n, sizeof n, 1, f) == 1) {
      buffer.resize(3 * n);
      if (std::fread(buffer.data(), sizeof(float), 3 * n, f) != 3 * n) break;
      const double t = static_cast<double>(stamp) * 1e-9;
      if (t < std::max(truth.front().t, estimate.front().t) || t > std::min(truth.back().t, estimate.back().t)) continue;
      const Pose& pose = at(truth, t, next_truth); const Estimate& e = at(estimate, t, next_estimate);
      Scan scan{stamp, {}, pose, e.p, e.yaw, {}, 0.0};
      std::vector<Eigen::Vector3d> points; points.reserve(n);
      for (unsigned i = 0; i < n; ++i) points.emplace_back(buffer[3 * i], buffer[3 * i + 1], buffer[3 * i + 2]);
      scan.points = thin(points, config);
      scans.push_back(std::move(scan));
    }
    if (f) std::fclose(f); }
  if (scans.size() < 100U) { std::fprintf(stderr, "only %zu scans within the truth's (%zu, %.1f to %.1f s) and the estimate's span (%zu, %.1f to %.1f s)\n", scans.size(), truth.size(), truth.front().t, truth.back().t, estimate.size(), estimate.front().t, estimate.back().t); return 1; }
  // The estimate laid on the truth by the first scan; each scan's attitude: the estimate's heading, the truth's tilt.
  // A run's heading is the map's, east-north-up or already north-east-down: the convention nearer the truth's. The
  // headings are compared 5 s into the record (a run's first rows carry the estimate's heading before it is set).
  const Scan& level = *std::find_if(scans.begin(), scans.end(), [&](const Scan& s) { return s.stamp >= scans.front().stamp + 5'000'000'000LL; });
  double turn = yawOf(level.truth.q) - level.yaw;
  if (world_frame) {
    const double converted = std::remainder(yawOf(level.truth.q) - (M_PI / 2.0 - level.yaw), 2.0 * M_PI);
    const bool enu = std::fabs(converted) < std::fabs(std::remainder(turn, 2.0 * M_PI));
    for (Scan& s : scans) s.yaw = enu ? M_PI / 2.0 - s.yaw : s.yaw;
    std::fprintf(stderr, "the run's heading read as %s; its turn from the truth's 5 s in %.2f deg\n", enu ? "east-north-up" : "north-east-down", 180.0 / M_PI * (enu ? converted : std::remainder(turn, 2.0 * M_PI)));
    turn = 0.0;
  }
  const Eigen::Matrix3d turn_matrix = Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d first_estimate = scans.front().estimate;
  for (std::size_t i = 0; i < scans.size(); ++i) {
    Scan& s = scans[i];
    s.estimate = turn_matrix * (s.estimate - first_estimate) + scans.front().truth.p;
    s.yaw += turn;
    const Eigen::Quaterniond tilt = Eigen::AngleAxisd(-yawOf(s.truth.q), Eigen::Vector3d::UnitZ()) * s.truth.q;
    s.rotation = Eigen::AngleAxisd(s.yaw, Eigen::Vector3d::UnitZ()) * tilt;
    s.path = i == 0 ? 0.0 : scans[i - 1].path + (s.estimate - scans[i - 1].estimate).norm();
  }
  std::vector<std::size_t> keyframes;
  for (std::size_t i = 0; i < scans.size(); ++i)
    if (keyframes.empty() || scans[i].path - scans[keyframes.back()].path >= number("kf_m")) keyframes.push_back(i);
  // The candidates by the estimate, and the nearest old keyframe by the truth (a true revisit within 1 m).
  std::vector<Task> tasks;
  std::FILE* kf_out = std::fopen((out + ".keyframes.csv").c_str(), "w");
  std::fprintf(kf_out, "stamp_ns,path_m,nearest_old_stamp_ns,nearest_old_m,candidates\n");
  for (std::size_t k = 0; k < keyframes.size(); ++k) {
    const Scan& b = scans[keyframes[k]];
    std::vector<std::pair<double, std::size_t>> near; double nearest = 1e9; long long nearest_stamp = 0;
    for (std::size_t j = 0; j < k; ++j) {
      const Scan& a = scans[keyframes[j]];
      if (b.stamp - a.stamp < static_cast<long long>(number("age_s") * 1e9) || b.path - a.path < number("path_m")) continue;
      const double true_distance = (b.truth.p - a.truth.p).norm();
      if (true_distance < nearest) { nearest = true_distance; nearest_stamp = a.stamp; }
      const double bound = number("margin_m") + number("slope") * (b.path - a.path);
      const double estimated = (b.estimate - a.estimate).norm();
      if (estimated <= bound) near.emplace_back(estimated, keyframes[j]);
    }
    std::sort(near.begin(), near.end());
    // The candidates are spread: the nearest, then the nearest at least spread_kf keyframes of path from those taken.
    std::vector<std::size_t> taken;
    for (const auto& [distance, index] : near) {
      if (taken.size() >= static_cast<std::size_t>(number("candidates"))) break;
      bool apart = true;
      for (std::size_t t : taken) if (std::fabs(scans[t].path - scans[index].path) < number("spread_kf") * number("kf_m")) apart = false;
      if (!apart) continue;
      taken.push_back(index);
      tasks.push_back({0, keyframes[k], index, number("margin_m") + number("slope") * (b.path - scans[index].path), k, keyframes[k]});
    }
    std::fprintf(kf_out, "%lld,%.2f,%lld,%.3f,%zu\n", b.stamp, b.path, nearest_stamp, nearest, taken.size());
  }
  std::fclose(kf_out);
  // The stress: places at least 10 m apart by the truth, B registered from A's estimated place against A's submap
  // and against the submap of the old keyframe nearest A at least spread_kf keyframes of path from it (the agreement a
  // closure asks of several old keyframes is asked of a false one too).
  std::mt19937 generator{static_cast<unsigned>(std::atoi(opt["seed"].c_str()))};
  std::uniform_int_distribution<std::size_t> pick{0U, keyframes.size() - 1U};
  for (std::size_t found = 0, tries = 0; found < static_cast<std::size_t>(number("stress")) && tries < 1000000U; ++tries) {
    const std::size_t a = keyframes[pick(generator)], b = keyframes[pick(generator)];
    if (scans[a].path < 5.0 || a == b || (scans[a].truth.p - scans[b].truth.p).norm() < 10.0) continue;
    std::size_t second = a; double nearest = 3.0;
    for (std::size_t k : keyframes) {
      const double d = (scans[k].estimate - scans[a].estimate).norm();
      if (std::fabs(scans[k].path - scans[a].path) >= number("spread_kf") * number("kf_m") && d < nearest && (scans[k].truth.p - scans[b].truth.p).norm() >= 10.0) { nearest = d; second = k; }
    }
    tasks.push_back({1, b, a, 0.0, keyframes.size() + found, a});
    if (second != a) tasks.push_back({1, b, second, 0.0, keyframes.size() + found, a});
    ++found;
  }
  const std::time_t started = std::time(nullptr);
  std::fprintf(stderr, "start %s  scans %zu keyframes %zu path %.0f m registrations %zu threads %s\n", std::strtok(std::ctime(&started), "\n"), scans.size(), keyframes.size(), scans.back().path, tasks.size(), opt["threads"].c_str());
  std::vector<Result> results(tasks.size());
  std::atomic<std::size_t> next_task{0U}, done{0U};
  std::mutex log_mutex;
  const auto work = [&] {
    for (std::size_t index = next_task++; index < tasks.size(); index = next_task++) {
      const Task& task = tasks[index]; const Scan& a = scans[task.a]; const Scan& b = scans[task.b];
      PointPlaneMap3D map{PointPlaneMapConfig3D{.cell_m = config.scan_voxel_m, .maximum_points_per_cell = config.maximum_points_per_cell}};
      std::size_t count = 0U; double last_path = a.path + config.keyframe_translation_m;
      for (std::size_t k = task.a + 1U; k-- > 0U && count < config.maximum_keyframes;) {
        if (last_path - scans[k].path < config.keyframe_translation_m) continue;
        std::vector<Eigen::Vector3d> world; world.reserve(scans[k].points.size());
        for (const Eigen::Vector3d& p : scans[k].points) world.push_back(scans[k].rotation * p + scans[k].estimate);
        map.insert(world, count, scans[k].stamp);
        last_path = scans[k].path; ++count;
      }
      PointPlaneRegistrationConfig3D registration_config;
      registration_config.maximum_correspondence_m = config.maximum_correspondence_m;
      registration_config.maximum_iterations = config.maximum_iterations;
      registration_config.convergence_translation_m = config.convergence_translation_m;
      registration_config.convergence_rotation_rad = config.convergence_rotation_rad;
      registration_config.robust_width_m = config.robust_width_m;
      const Eigen::Vector3d prior = scans[task.prior].estimate;
      const PointPlaneRegistration3D r = registerPointsToPlanes(map, b.points, prior, b.rotation, registration_config);
      const double turn_deg = 180.0 / M_PI * std::remainder(yawOf(r.rotation) - b.yaw, 2.0 * M_PI);
      const Eigen::Vector3d claimed = r.position - a.estimate, real = b.truth.p - a.truth.p;
      results[index] = {task.kind, b.stamp, a.stamp, real.norm(), (b.estimate - a.estimate).norm(), task.bound, r.converged, r.matched_fraction, r.residual_rms_m, r.information_per_point, (r.position - prior).norm(), turn_deg, (claimed - real).norm(), r.position, yawOf(r.rotation), task.group, claimed.norm(), r.matched_fraction * static_cast<double>(b.points.size())};
      const std::size_t finished = ++done;
      if (finished % 500U == 0U) { const std::scoped_lock lock{log_mutex}; std::fprintf(stderr, "  done %zu of %zu elapsed %ld s\n", finished, tasks.size(), static_cast<long>(std::time(nullptr) - started)); }
    }
  };
  std::vector<std::thread> threads;
  for (int i = 0; i < std::atoi(opt["threads"].c_str()); ++i) threads.emplace_back(work);
  for (std::thread& thread : threads) thread.join();
  std::FILE* pairs_out = std::fopen((out + ".pairs.csv").c_str(), "w");
  std::fprintf(pairs_out, "kind,stamp_b_ns,stamp_a_ns,apart_m,estimated_m,bound_m,converged,matched_fraction,residual_rms_m,information_per_point,innovation_m,innovation_deg,error_m,registered_n,registered_e,registered_d,registered_yaw,group,claimed_m,matched_points\n");
  for (const Result& r : results)
    std::fprintf(pairs_out, "%s,%lld,%lld,%.3f,%.3f,%.2f,%d,%.4f,%.4f,%.5f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.5f,%zu,%.3f,%.0f\n", r.kind == 0 ? "candidate" : "stress", r.b, r.a, r.apart, r.estimated, r.bound, r.converged ? 1 : 0, r.matched, r.residual, r.information, r.innovation_m, r.innovation_deg, r.error_m, r.registered.x(), r.registered.y(), r.registered.z(), r.registered_yaw, r.group, r.claimed_m, r.points);
  std::fclose(pairs_out);
  std::fprintf(stderr, "end elapsed %ld s\n", static_cast<long>(std::time(nullptr) - started));
  return 0;
}
