#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

// Lidar-inertial odometry (LIO): where the vehicle is, from its own IMU and its
// own lidar, with no satellite, compass or simulator truth in the loop. The
// frame is the autopilot's local NED frame with the origin at the declared
// initial pose; the body is FRD, the lidar's points arrive in the body frame.
// The IMU propagates the state between scans and gives every scan its
// starting guess; each scan is registered point-to-plane against a sliding
// window of the scans before it, and the registered pose corrects the state.
// The submaps are the estimator's own and never the planner's obstacle
// memory: a map assembled from the pose under estimation would confirm that
// pose's error.

namespace drone_city_nav {

struct LidarInertialImuSample {
  std::int64_t stamp_ns{0};
  Eigen::Vector3d gyro_radps{Eigen::Vector3d::Zero()};
  Eigen::Vector3d accelerometer_mps2{Eigen::Vector3d::Zero()};
};

struct LidarInertialOdometryConfig {
  // The scan is thinned to one point per cell of this size before
  // registration; the submap keeps its points in cells of the same size.
  double scan_voxel_m{0.4};
  // A thinned scan larger than this keeps every k-th point: inside a
  // structure a 0.4 m thinning still leaves 11 000 points (r358), and the
  // registration has to fit the scan period.
  std::size_t maximum_scan_points{4000U};
  double minimum_range_m{1.0};
  double maximum_range_m{35.0};
  // A scan point matches the nearest submap point within this distance.
  double maximum_correspondence_m{1.0};
  std::size_t maximum_iterations{10U};
  double convergence_translation_m{1.0e-3};
  double convergence_rotation_rad{1.0e-4};
  // Huber width of the point-to-plane residual.
  double robust_width_m{0.2};
  // A registered scan joins the submap once the vehicle has moved this far
  // or turned this much since the last one it inserted.
  double keyframe_translation_m{0.5};
  double keyframe_rotation_rad{0.17};
  std::size_t maximum_keyframes{40U};
  // Keyframes overlap, and every point of a cell is a candidate for every
  // query that reaches it; six keep the nearest search inside the scan
  // period where twenty did not (r357: 217 ms per scan at 300 000 points).
  std::size_t maximum_points_per_cell{6U};
  // When a scan fails to register from the propagated pose, it is tried
  // again from the last registered pose carried forward at its velocity,
  // with the search one ring of cells wider (0.8 to 1.2 m at the default
  // cell against 0.4 to 0.8) and correspondences accepted up to the
  // distance widened by this factor; until a scan registers again the
  // position holds there and only the attitude follows the gyroscope, so a
  // lost scan cannot send the estimate running.
  double recovery_correspondence_factor{3.0};
  // The registration is healthy when at least this share of the scan
  // matched and the residual stayed under this width. A translational axis
  // whose information per matched point falls under the floor is
  // degenerate: a bare corridor leaves its own axis free, and along it the
  // registration is no measurement at all; the IMU carries the motion and
  // its uncertainty grows there.
  double minimum_matched_fraction{0.3};
  // Or at least this many matched points, whatever their share: in a very
  // large hall the far walls and the ceiling give sparse points without
  // planes, so the share falls while the registration stays sound. At the
  // dark hall's pad the share alone (0.18 of 3 955 points) refused every
  // scan and the vehicle never armed (r2179); in the climb from that pad
  // 261 to 407 points of 2 900 to 3 300 match the near wall and the floor at
  // a residual of 0.03 to 0.06 m with 0.011 to 0.013 of information per
  // point (r2366: a floor of 500 refused them, the estimate froze and the
  // vehicle came down on the pad). 200 lies under the least of those with a
  // margin of 1.3 and far above what an empty scan matches; the urban
  // flights match 0.72 to 0.97 of about 3 400 and never read the count.
  std::size_t minimum_matched_points{200U};
  double maximum_residual_rms_m{0.5};
  // A bare straight tunnel reads 0.000 to 0.003 along its axis (r3914); a
  // sloped one, whose axis the barometer's prior observes through its
  // vertical part, 0.008 to 0.014, and held its axis while it was read
  // (r3929 at 0.011 to 0.014; at 0.009, under the 0.01 this floor stood at,
  // the axis went to the IMU and the estimate left the truth at 0.3 m/s).
  double minimum_information_per_point{0.005};
  // How long the IMU alone may carry a degenerate axis, scan after scan,
  // before the estimate is no longer healthy: the velocity the axis entered
  // with stays, and what the accelerometer reads too much is added to it. In
  // a straight tunnel the estimate was 17 m off after 13 s and 99.5 m off
  // after 43 s, healthy throughout, and the vehicle flew on it into the
  // tunnel's end (r3176). A scan whose degenerate axis took the rotors'
  // drag as its velocity (rotor_drag_1ps) is not the IMU alone and does not
  // count.
  double maximum_degenerate_dead_reckoning_s{10.0};
  // The rotors' drag: the accelerometer's reading across the rotor axis is
  // the body's velocity there times this, plus an offset the estimator
  // learns while the scans observe every axis (0.104 1/s and offsets of
  // -0.02 to -0.11 m/s^2 that walk by the minute on r3916's record, the
  // lidar airframe). Along a degenerate axis it is fused as that axis's
  // velocity with this deviation a scan (0.45 m/s of error that stays for a
  // second, and as much again for each metre a second the axis is carried
  // at: the coefficient is not one for every speed): on the record a horizontal axis
  // left to it for 40 s ends with 0.21 m/s of velocity error at the median and 0.58 at
  // the 95th percentile, on the IMU with its bias 0.46 and 1.20. Zero fuses
  // nothing. The coefficient is the airframe's and must be fitted for
  // another.
  double rotor_drag_1ps{0.104};
  double rotor_drag_velocity_deviation_mps{1.4};
  // A source that observes the axis the scans do not (specification K129:
  // the forward stereo pair, read by the stack's visual-inertial estimator
  // beside this one) gives the body's velocity; along a degenerate axis it is
  // taken in the drag's place, a Kalman step a scan with this deviation (the
  // pair's velocity along such an axis stood 0.13 to 0.41 m/s off at the
  // 95th percentile with no offset, r5623 to r5625). A reading older than
  // the age, two of the pair's frames, is none.
  double axis_velocity_deviation_mps{0.2};
  double maximum_axis_velocity_age_s{0.3};
  // An observed axis whose registered position lies farther from the prior
  // than this many standard deviations of the prior and the measurement
  // together is no measurement for that scan either.
  double innovation_gate_sigma{5.0};
  // The registered position updates position and velocity together in a
  // Kalman step: the IMU's motion since the last registered scan is the
  // prior, with the uncertainty white acceleration noise of this density
  // adds over the interval, and the registration is the measurement, with
  // its variance along each axis from the registration's information,
  // floored at this variance, and along an axis it could not observe it
  // carried none.
  double acceleration_noise_mps2{0.5};
  double minimum_position_variance_m2{1.0e-3};
  double gravity_mps2{9.80665};
  // The share of the rotation the IMU missed over a scan interval that is
  // attributed to the gyroscope bias, per scan, and the bias the estimator
  // will believe. r357 flew with 0.05 of the error per scan divided by the
  // interval, ten times this, and the heading ran away within ten seconds.
  double gyro_bias_gain{0.005};
  // The share of the acceleration the IMU carried too much over a scan
  // interval that is attributed to the accelerometer's bias, per scan: the
  // velocity the scans took back along the axes they observed, over the
  // interval, turned into the body, and the bias the estimator will believe.
  // Without it an axis the scans do not observe rode a propagation 0.06 m/s^2
  // off (the median of r3916's record): 3.6 m in ten seconds, and r3914's
  // memory laid 4.5 m off after one straight tunnel.
  double accelerometer_bias_gain{0.005};
  double maximum_accelerometer_bias_mps2{0.2};
  // The share of the points' own information about each horizontal axis an
  // outside level (observeAttitude, the autopilot's attitude) weighs in every
  // registration (PointPlaneRegistrationConfig3D::tilt_prior_share); zero
  // leaves the map's level to the map. One, measured on the replays of
  // 2026-10-25: an IMU mount error of 0.4 degrees seeded a map tilt of 0.16
  // to 0.30 degrees and a height 0.35 to 0.53 m off at share zero, and at
  // share one the tilt's median was nought and the height within 0.17 m.
  // A scan after one that left an axis to the IMU takes the outside level
  // about that axis alone (specification K70): across it the autopilot's
  // level rests on this estimate's velocity and follows the estimate's own
  // error; about it the scans of a tunnel hold little.
  double tilt_prior_share{1.0};
  // An outside attitude older than this at the scan's stamp is not used.
  double maximum_attitude_age_s{0.2};
  // The share of the points' own information about z an outside height
  // (observeHeight, the barometer against the rest's datum) weighs in
  // every registration (PointPlaneRegistrationConfig3D::height_prior_share);
  // zero leaves the map's height to the map. A fiftieth: the map's height
  // relaxes to the barometer over some fifty scans, five seconds, and takes
  // a fiftieth of the barometer's noise a keyframe (the simulated barometer:
  // 50 Hz, 3 Pa, a quarter of a metre a sample, so 5 mm). The height is
  // taken raw: a smoothing of half a second lagged a climb by up to a metre
  // (r2145), and the registrations are the smoother. A degenerate axis that
  // climbs takes the height along itself in the filter (specification K70),
  // against an offset of the pose's z learned at this share a scan while
  // every axis is observed.
  double height_prior_share{0.02};
  // An outside height older than this at the scan's stamp is not used, and
  // one farther than this from the pose is not believed as the
  // registration's prior (along a climbing degenerate axis it is the pose
  // that is off, and the height is taken at any distance).
  double maximum_height_age_s{0.5};
  double maximum_height_innovation_m{2.0};
  // The share of the points' own information about the heading an outside
  // heading (observeMagneticField: the field's horizontal direction through
  // the pose's attitude against its direction at rest) weighs in every
  // registration (PointPlaneRegistrationConfig3D::heading_prior_share;
  // specification K133); zero leaves the map's heading to the map. A
  // five-hundredth: the map's heading relaxes to the field over some five
  // hundred scans. The field is turned through the estimate's own attitude,
  // and where it dips steeply an error of the level reads as a larger one
  // of the heading (twice at a dip of 63 degrees): a fiftieth, the height's
  // share, copied the level's error into the heading (three records of the
  // finals world's tunnels 0.89 to 1.25 m of place at the 95th percentile),
  // a five-hundredth averages it over a flight's turns (0.27 to 0.94 m over
  // fifteen replays of them, 0.31 to 1.57 m with no field; a thousandth and
  // a two-hundredth each leave a replay over a metre). Nothing holds the
  // heading otherwise: it walked 0.5 to 0.9 degree in ten to fifteen
  // minutes of those tunnels (r5623 to r5625).
  double heading_prior_share{0.002};
  // A field older than this at the scan's stamp is not used, and one whose
  // direction stands farther than this from the rest's is a disturbed field,
  // left out reading by reading (K60's twenty degrees; never latched).
  double maximum_field_age_s{0.05};
  double maximum_field_turn_rad{0.35};
  // The IMU samples the level and the gyroscope bias at rest are taken from
  // before the first scan is registered: scans that come sooner are let go.
  // In flight the first scan found 2 to 9 samples (0.02 to 0.09 s) where the
  // replay of a record found 1954; a level read from a few samples carries
  // their noise into the map's tilt, a different tilt every flight. A hundred
  // and twenty-five: half a second at the autopilot's 250 Hz, every sample
  // through its bridge since 2026-11-05 (scripts/setup_px4_autopilot.sh).
  std::size_t minimum_rest_samples{125U};
  double maximum_gyro_bias_radps{0.05};
};

struct LidarInertialEstimate {
  std::int64_t stamp_ns{0};
  Eigen::Vector3d position_ned_m{Eigen::Vector3d::Zero()};
  // Hamilton quaternion rotating the body FRD frame into NED.
  Eigen::Quaterniond body_to_ned{Eigen::Quaterniond::Identity()};
  // The scan's registration took the outside heading (specification K133),
  // the outside level and the outside height (K45).
  bool heading_held{false};
  bool level_held{false};
  bool height_held{false};
  Eigen::Vector3d velocity_ned_mps{Eigen::Vector3d::Zero()};
  Eigen::Vector3d position_variance_m2{Eigen::Vector3d::Zero()};
  Eigen::Vector3d orientation_variance_rad2{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity_variance_m2ps2{Eigen::Vector3d::Zero()};
  // The accelerometer's bias the estimator holds, in the body frame.
  Eigen::Vector3d accelerometer_bias_mps2{Eigen::Vector3d::Zero()};
  bool healthy{false};
  // How far behind the scan the last IMU sample was when the scan was
  // registered; the prior is only as current as this.
  std::int64_t imu_lag_ns{0};
  double matched_fraction{0.0};
  double residual_rms_m{0.0};
  double information_per_point{0.0};
  // Translational axes the registration could not observe this scan.
  std::size_t degenerate_axes{0U};
  // A degenerate axis of this scan took the outside source's velocity.
  bool axis_velocity_fused{false};
  std::size_t gated_axes{0U};
  // The position correction the registration applied to the IMU's guess,
  // along the direction of motion (positive ahead); a constant value here
  // is a stamp offset between the scan and the IMU, not motion.
  double correction_along_track_m{0.0};
  std::size_t iterations{0U};
  std::size_t scan_points{0U};
  std::size_t submap_points{0U};
  std::size_t keyframes{0U};
};

// A scan as the estimator registers it: one point a cell (the cell's
// centroid) within the range band, the cells made coarser until the scan
// fits maximum_scan_points. The loop closure keeps its keyframes so.
[[nodiscard]] std::vector<Eigen::Vector3d>
thinLidarScan(const std::vector<Eigen::Vector3d>& points_body,
              const LidarInertialOdometryConfig& config);

class LidarInertialOdometry {
public:
  explicit LidarInertialOdometry(const LidarInertialOdometryConfig& config);
  ~LidarInertialOdometry();
  LidarInertialOdometry(const LidarInertialOdometry&) = delete;
  LidarInertialOdometry& operator=(const LidarInertialOdometry&) = delete;

  // The declared initial pose: where the vehicle stands and which way it
  // faces, in NED, at the stamp. Roll and pitch come from the accelerometer
  // samples seen at rest before the first scan.
  void initialize(std::int64_t stamp_ns, const Eigen::Vector3d& position_ned_m,
                  double heading_rad);
  [[nodiscard]] bool initialized() const noexcept;

  void addImu(const LidarInertialImuSample& sample);
  // An outside level of the body (the autopilot's attitude, body FRD to NED):
  // its roll and pitch hold the submap level in the registrations that
  // follow (tilt_prior_share); its heading is not read.
  void observeAttitude(std::int64_t stamp_ns, const Eigen::Quaterniond& body_to_ned);
  // The magnetometer's field in the body (forward, right, down; any unit):
  // its horizontal direction through the pose's attitude, against the mean
  // direction while the pose rests where the first reading found it, is the
  // outside heading of the registrations that follow (heading_prior_share).
  void observeMagneticField(std::int64_t stamp_ns, const Eigen::Vector3d& field_frd);
  // An outside height of the body, up from any origin (the barometer's, as
  // pressure over 12.013 Pa a metre): its change since the rest, the mean of
  // the heights for as long as the pose stayed where the first found it,
  // holds the submap's height in the registrations that follow
  // (height_prior_share).
  void observeHeight(std::int64_t stamp_ns, double height_up_m);
  // An outside velocity of the body (FRD), from a source that observes what
  // the scans may not: held for the scans that follow within
  // maximum_axis_velocity_age_s, and taken along a degenerate axis alone.
  void observeBodyVelocity(std::int64_t stamp_ns,
                           const Eigen::Vector3d& velocity_frd_mps);

  // One scan, its points in the body FRD frame at `stamp_ns`, on the same
  // clock as the IMU samples; returns the estimate at that stamp. The IMU
  // samples since the last scan are integrated up to the stamp for the
  // scan's starting guess, so a scan processed late still registers where
  // it was taken.
  [[nodiscard]] LidarInertialEstimate
  addScan(std::int64_t stamp_ns, const std::vector<Eigen::Vector3d>& points_body);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace drone_city_nav
