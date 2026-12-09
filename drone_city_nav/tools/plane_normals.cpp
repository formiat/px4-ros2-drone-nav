// plane_normals SCANS.bin GZ_POSE.csv QUERIES.csv OUT.csv [cell=M] [ring=N] [reach=M]
// [range=MIN,MAX] [points=N]: the estimators' cell planes (point_plane_map_3d) at the
// true walls (tools/inspection_plane.py queries), roadmap item 64's third use measured
// before it is built. The flight's depth points (scans.bin of
// tools/lio/extract_stack_bag.py: repeated [int64 stamp_ns][uint32 n][n*3 float32],
// body FRD at base_link) within the range band (default 1 to 35 m, the lidar-inertial
// estimator's), at most `points` of a scan evenly (default 3000, the stereo map's), are
// laid into the plane map at the true pose (gz_pose.csv: t, x, y, z, qw, qx, qy, qz,
// body FLU to the ENU map at the model's origin, base_link 0.24 m above it), so that
// the planes carry the map's own fit and not the estimate's drift. Each query (t_ns,
// the true surface point, its normal) is answered when the scans reach its moment: the
// map's nearest point within reach (default 0.6 m) and its cell's normal. OUT.csv:
// t_ns,x,y,z,tx,ty,tz,found,px,py,pz,nx,ny,nz. Prints the scans read and the queries
// answered every 10 000 scans.
#include "drone_city_nav/point_plane_map_3d.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using drone_city_nav::PointPlaneMap3D;
using drone_city_nav::PointPlaneMapConfig3D;

namespace {

struct Pose {
  double t;
  Eigen::Vector3d p;
  Eigen::Quaterniond q;
};

struct Query {
  long long t_ns;
  Eigen::Vector3d surface;
  Eigen::Vector3d normal;
};

bool poseAt(const std::vector<Pose>& poses, std::size_t& cursor, double t, Pose& out) {
  while (cursor + 1 < poses.size() && poses[cursor + 1].t <= t)
    ++cursor;
  if (poses.empty() || t < poses.front().t || cursor + 1 >= poses.size())
    return false;
  const Pose& a = poses[cursor];
  const Pose& b = poses[cursor + 1];
  const double span = b.t - a.t;
  const double s = span > 0.0 ? (t - a.t) / span : 0.0;
  out.t = t;
  out.p = a.p + s * (b.p - a.p);
  out.q = a.q.slerp(s, b.q);
  return true;
}

} // namespace

int main(int argc, char** argv) {
  if (argc < 5) {
    std::fprintf(stderr, "usage: plane_normals SCANS.bin GZ_POSE.csv QUERIES.csv "
                         "OUT.csv [cell=M] [ring=N] [reach=M] "
                         "[range=MIN,MAX] [points=N]\n");
    return 2;
  }
  PointPlaneMapConfig3D config;
  int ring = 1;
  double reach = 0.6, range_min = 1.0, range_max = 35.0;
  std::size_t points_per_scan = 3000U;
  for (int i = 5; i < argc; ++i) {
    const std::string kv = argv[i];
    const auto eq = kv.find('=');
    const std::string name = kv.substr(0, eq);
    const char* value = kv.c_str() + eq + 1;
    if (name == "cell")
      config.cell_m = std::atof(value);
    else if (name == "ring")
      ring = std::atoi(value);
    else if (name == "reach")
      reach = std::atof(value);
    else if (name == "range")
      std::sscanf(value, "%lf,%lf", &range_min, &range_max);
    else if (name == "points")
      points_per_scan = static_cast<std::size_t>(std::atol(value));
  }
  std::vector<Pose> poses;
  if (std::FILE* f = std::fopen(argv[2], "r")) {
    double t, x, y, z, qw, qx, qy, qz;
    while (std::fscanf(f, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf%*[^\n]", &t, &x, &y, &z, &qw,
                       &qx, &qy, &qz) == 8) {
      poses.push_back({t, {x, y, z}, Eigen::Quaterniond{qw, qx, qy, qz}.normalized()});
    }
    std::fclose(f);
  }
  std::vector<Query> queries;
  if (std::FILE* f = std::fopen(argv[3], "r")) {
    long long t;
    double x, y, z, nx, ny, nz;
    while (std::fscanf(f, "%lld,%lf,%lf,%lf,%lf,%lf,%lf%*[^\n]", &t, &x, &y, &z, &nx,
                       &ny, &nz) == 7) {
      queries.push_back({t, {x, y, z}, {nx, ny, nz}});
    }
    std::fclose(f);
  }
  std::FILE* scans = std::fopen(argv[1], "rb");
  std::FILE* out = std::fopen(argv[4], "w");
  if (scans == nullptr || out == nullptr || poses.empty()) {
    std::fprintf(stderr, "cannot read the scans, the truth or write the output\n");
    return 1;
  }
  std::fprintf(stderr, "start: %zu truth poses, %zu queries\n", poses.size(),
               queries.size());
  std::fprintf(out, "t_ns,x,y,z,tx,ty,tz,found,px,py,pz,nx,ny,nz\n");
  PointPlaneMap3D map{config};
  const Eigen::Matrix3d frd_to_flu = Eigen::Vector3d{1.0, -1.0, -1.0}.asDiagonal();
  const Eigen::Vector3d base_link{0.0, 0.0, 0.24};
  std::size_t cursor = 0, next_query = 0, scan_count = 0, with_plane = 0;
  std::vector<float> raw;
  std::vector<Eigen::Vector3d> world;
  const auto answer = [&](long long until_ns) {
    while (next_query < queries.size() && queries[next_query].t_ns <= until_ns) {
      const Query& q = queries[next_query++];
      Eigen::Vector3d point = Eigen::Vector3d::Zero(), normal = Eigen::Vector3d::Zero();
      const bool plane =
          !map.empty() && map.nearest(q.surface, reach, q.t_ns, ring, point, normal);
      with_plane += plane ? 1U : 0U;
      std::fprintf(
          out, "%lld,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f,%d,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f\n",
          q.t_ns, q.surface.x(), q.surface.y(), q.surface.z(), q.normal.x(),
          q.normal.y(), q.normal.z(), plane ? 1 : 0, point.x(), point.y(), point.z(),
          normal.x(), normal.y(), normal.z());
    }
  };
  long long stamp = 0;
  unsigned int n = 0;
  while (std::fread(&stamp, sizeof stamp, 1, scans) == 1 &&
         std::fread(&n, sizeof n, 1, scans) == 1) {
    raw.resize(static_cast<std::size_t>(n) * 3U);
    if (std::fread(raw.data(), sizeof(float), raw.size(), scans) != raw.size())
      break;
    answer(stamp - 1);
    Pose pose;
    if (!poseAt(poses, cursor, static_cast<double>(stamp) * 1e-9, pose))
      continue;
    const Eigen::Matrix3d r = pose.q.toRotationMatrix();
    const Eigen::Vector3d origin = pose.p + r * base_link;
    world.clear();
    const std::size_t stride =
        std::max<std::size_t>(1U, (n + points_per_scan - 1U) / points_per_scan);
    for (unsigned int i = 0; i < n; ++i) {
      const Eigen::Vector3d body =
          frd_to_flu * Eigen::Vector3d{raw[3 * i], raw[3 * i + 1], raw[3 * i + 2]};
      const double range = body.norm();
      if (range < range_min || range > range_max)
        continue;
      const Eigen::Vector3d point = origin + r * body;
      if (i % stride == 0U)
        world.push_back(point);
    }
    map.insert(world, scan_count, stamp);
    if (++scan_count % 10000 == 0) {
      std::fprintf(stderr, "  done %zu scans, %zu of %zu queries answered\n",
                   scan_count, next_query, queries.size());
    }
  }
  answer(stamp);
  std::fprintf(stderr, "end: %zu scans, %zu queries answered, %zu with a plane\n",
               scan_count, next_query, with_plane);
  std::fclose(scans);
  std::fclose(out);
  return 0;
}
