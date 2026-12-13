#pragma once
// Loop closure for the lidar-inertial estimate (roadmap item 41, the lidar
// set; specification K107). A place passed again is proposed by the estimate
// itself: the old keyframes within the drift's bound of the filter's pose.
// The keyframe's scan is registered scan to submap against each of them, from
// the filter's pose, by the estimator's own point-to-plane registration over
// a submap built as the estimator builds its own; a closure is one
// measurement, accepted on gates set on seven recordings before this code
// (log/tools/scm/part3/closure/gates.md: no place taken for another, a
// closure on 147 of their 155 loops) and dropped otherwise, every time anew.
// A pose graph over the keyframes (pose_graph_4dof.hpp) takes the closure
// with its heading, and the estimate's frame is put where the graph has the
// keyframe against the first keyframe laid at its place, as that one was
// laid (PoseGraph4Dof::laid: the obstacle memory stays as laid, and a frame
// that followed the graph's own nodes laid a later pass a voxel beside the
// first), by a bounded turn and shift: the offset the node applies to what
// it publishes. The filter is not touched, and nothing about a place is kept
// beyond its keyframe.

#include "drone_city_nav/lidar_inertial_odometry.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace drone_city_nav {

struct LidarLoopClosureConfig {
  // A keyframe every this far along the filter's path: the spacing the
  // estimator's own submap keeps (keyframe_translation_m), so that an old
  // keyframe's submap is built of the same scans the estimator's was.
  double keyframe_step_m{0.5};
  // A keyframe is read for a closure every this far along the path.
  double reading_step_m{1.0};
  // A candidate is old: this long ago and this far back along the path.
  std::int64_t candidate_age_ns{30'000'000'000};
  double candidate_path_m{20.0};
  // And near by the estimate: within the drift's bound of the path between
  // them, the margin and the slope (K93 measured 0.2 to 0.9 m a kilometre).
  double bound_margin_m{2.0};
  double bound_slope{0.002};
  // And as far again as the IMU may have carried a degenerate axis between
  // them: a straight tunnel's axis carried 5.5 to 6.1 m in 26 s (r4254, its
  // record and its replay). Such a candidate, farther than the bound without
  // it, is registered from its own place, the hypothesis that the vehicle is
  // back where it was: a registration from the estimate that far off finds
  // no correspondence within the metre it searches. Its innovation may reach
  // the bound's growth over the gate.
  double dead_reckoning_mps{0.25};
  // The nearest this many by the estimate, this far apart along their path.
  std::size_t candidates{3U};
  double candidate_spread_m{2.0};
  // Where the estimator carried an axis on the IMU since an old keyframe,
  // hypotheses over the grown bound besides: this many, this far apart, each
  // registered from its own place; the ones near the vehicle's true place
  // agree, the others fail the gates or each other.
  std::size_t carried_candidates{8U};
  double carried_spread_m{1.0};
  // A registration passes on these gates (the seven recordings: a true
  // revisit's matched fraction 0.79 to 0.92 at its 5th percentile and its
  // residual 0.057 to 0.073 m at its 95th; the residual is what cuts two
  // pairs of the finals world's tunnels 42 and 44 m apart, at 0.0617 and
  // 0.0623 m).
  double minimum_matched_fraction{0.75};
  std::size_t minimum_matched_points{200U};
  // Every axis observed, by the estimator's own floor of a degenerate one
  // (minimum_information_per_point): a registration that leaves an axis to
  // nothing places nothing along it. The passing registrations of the
  // recordings read 0.018 at the least.
  double minimum_information_per_point{0.005};
  double maximum_residual_rms_m{0.06};
  // The registration's move from the filter's pose: the drift it corrects.
  double maximum_innovation_m{4.0};
  double maximum_innovation_yaw_rad{0.0524};
  // A closure is this many passing registrations of the keyframe that agree.
  std::size_t agreement{2U};
  double agreement_m{0.3};
  double agreement_yaw_rad{0.0175};
  // The registration that claims the least distance from its old keyframe
  // is the closure's pair, and it claims this or less: on the recordings a
  // pair registered correctly 2 to 4 m from its old keyframe was common.
  double maximum_claimed_m{1.5};
  // The graph's edges: the odometry between neighbours to a centimetre and a
  // percent of the step and a hundredth of a degree, and to the dead
  // reckoning's growth where an axis was carried on the IMU; a closure's shift to a
  // decimetre and its turn to a fifth of a degree (the lidar's heading is the
  // closure's to take: a closure of the position alone made a flight worse,
  // r4255, 1.21 to 2.05 m).
  double odometry_base_sigma_m{0.01};
  double odometry_step_sigma{0.01};
  double odometry_turn_sigma_rad{0.000175};
  double closure_sigma_m{0.10};
  double closure_turn_sigma_rad{0.0035};
  int graph_iterations{5};
  // The published estimate follows the graph at these rates (the stereo
  // set's frame offset, item 40): the autopilot's fusion of the external
  // position takes motion, and a jump it may refuse.
  double offset_rate_mps{0.2};
  double offset_yaw_rate_radps{0.0175};
};

// A keyframe's reading is taken this many scans after its keyframe, in a
// flight and in its replay alike, so that both take it at the same scan; the
// scan's thread waits for it only when it is later than that. With the
// carried hypotheses a reading registers up to eleven candidates, 1.13 to
// 1.24 s in the finals world's tunnels (r5001), and at five scans the
// estimator's pose stood 0.7 s while the thread waited.
inline constexpr int kLidarLoopReadingScans{20};

// From the filter's frame to the published one, the obstacle memory's: a
// turn about the vertical, then a shift.
struct LidarFrameOffset {
  double yaw_rad{0.0};
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};

  [[nodiscard]] Eigen::Matrix3d rotation() const {
    return Eigen::AngleAxisd{yaw_rad, Eigen::Vector3d::UnitZ()}.toRotationMatrix();
  }

  [[nodiscard]] Eigen::Vector3d apply(const Eigen::Vector3d& position) const {
    return rotation() * position + translation;
  }
};

// One keyframe's reading, for the node's log line and the check against the
// truth.
struct LidarLoopClosureReport {
  // none (no candidate), unregistered (no registration passed), single (too
  // few agree), far (the pair claims more than its bound), or accepted.
  const char* outcome{"none"};
  std::int64_t stamp_ns{0};
  std::int64_t matched_stamp_ns{0};
  std::size_t keyframes{0U};
  std::size_t candidates{0U};
  std::size_t passing{0U};
  std::size_t agreeing{0U};
  double matched_fraction{0.0};
  double residual_rms_m{0.0};
  double information_per_point{0.0};
  double innovation_m{0.0};
  double innovation_yaw_rad{0.0};
  double claimed_m{0.0};
  double path_between_m{0.0};
  bool accepted{false};
  // The frame offset that puts the keyframe where the obstacle memory has
  // its place, after an accepted closure.
  LidarFrameOffset target;
  double reading_ms{0.0};
  std::uint64_t closures{0U};
};

class LidarLoopClosure {
public:
  LidarLoopClosure(const LidarLoopClosureConfig& config,
                   const LidarInertialOdometryConfig& estimator);
  ~LidarLoopClosure();
  LidarLoopClosure(const LidarLoopClosure&) = delete;
  LidarLoopClosure& operator=(const LidarLoopClosure&) = delete;

  // Whether the filter's position is a keyframe's: a keyframe step from the
  // last one.
  [[nodiscard]] bool due(const Eigen::Vector3d& position_ned_m) const;

  // A keyframe: the scan as the estimator thinned it (thinLidarScan), the
  // filter's pose, and how long in all the estimator has carried a degenerate
  // axis on the IMU (LidarInertialEstimate::degenerate_axes, scan by scan).
  // Its index, and whether it is one to read.
  struct Added {
    std::size_t index{0U};
    bool read{false};
  };

  Added add(std::int64_t stamp_ns, const std::vector<Eigen::Vector3d>& points_body,
            const Eigen::Vector3d& position_ned_m,
            const Eigen::Quaterniond& body_to_ned, double dead_reckoned_s);

  // The reading of the keyframe `index`: its candidates registered and gated,
  // from the keyframes up to it alone. With `act` an accepted closure enters
  // the graph and the report carries the frame offset it calls for; without
  // it (the measuring mode) nothing is moved. One reading at a time; it may
  // run on its own thread beside add().
  [[nodiscard]] LidarLoopClosureReport read(std::size_t index, bool act);

  // The frame offset the published estimate carries moves to `target` at the
  // rates; apply() moves it by the interval since the last estimate and
  // returns the estimate in the graph's frame. With no closure taken the
  // estimate is returned as it came.
  void retarget(const LidarFrameOffset& target);
  [[nodiscard]] LidarInertialEstimate apply(const LidarInertialEstimate& estimate);
  [[nodiscard]] LidarFrameOffset applied() const;

  // The log line of a keyframe's reading.
  [[nodiscard]] static std::string summary(const LidarLoopClosureReport& report);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace drone_city_nav
