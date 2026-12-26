#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

// Visual-inertial odometry (VIO): where the vehicle is, from its own IMU and
// its own stereo pair, with no satellite, compass, lidar or simulator truth in
// the loop (GNSS-denied). A stereo multi-state constraint Kalman filter
// (MSCKF): the state is the
// body pose, velocity and the two IMU biases with a sliding set of cloned
// body poses, one per frame; no point is ever a state. The IMU propagates the
// state and its covariance between frames. A feature is used once, when its
// track ends or outgrows the window: it is triangulated from every
// observation, its residuals are projected onto the left null space of its
// own Jacobian, so the point's error leaves the equations, and what remains
// constrains the cloned poses in one Kalman step. Jacobians are evaluated at
// the first estimate of every pose (FEJ): a filter that re-linearizes at each
// new estimate gains information along the global heading and position,
// which no camera observes, and reports a certainty it does not have.
//
// The frame is the autopilot's local NED frame with the origin at the
// declared initial pose; the body is FRD. The library reads Eigen and
// nothing else: the images are tracked outside it, and observations arrive
// as normalized image coordinates.

namespace drone_city_nav {

struct VisualInertialImuSample {
  std::int64_t stamp_ns{0};
  Eigen::Vector3d gyro_radps{Eigen::Vector3d::Zero()};
  Eigen::Vector3d accelerometer_mps2{Eigen::Vector3d::Zero()};
};

// One feature seen by both cameras in one frame. The coordinates are
// normalized (x / z, y / z) in each camera's optical frame: x right, y down,
// z along the optical axis.
struct StereoFeatureObservation {
  std::uint64_t id{0U};
  Eigen::Vector2d left{Eigen::Vector2d::Zero()};
  Eigen::Vector2d right{Eigen::Vector2d::Zero()};
};

// Where a camera's optical frame sits in the body FRD frame.
struct VisualInertialCameraMount {
  Eigen::Quaterniond camera_to_body{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d position_body_m{Eigen::Vector3d::Zero()};
};

struct VisualInertialOdometryConfig {
  VisualInertialCameraMount left_camera;
  VisualInertialCameraMount right_camera;
  // Cloned poses kept; the oldest leaves when one more arrives.
  std::size_t maximum_clones{12U};
  // A track shorter than this many frames constrains nothing worth its
  // rows: one stereo frame alone only restates the fixed baseline.
  std::size_t minimum_track_frames{3U};
  // Features used in one update, the longest tracks first.
  std::size_t maximum_features_per_update{40U};
  // Standard deviation of one image coordinate, normalized: pixels over the
  // focal length.
  double observation_noise{2.7e-3};
  // A triangulated point is kept within these distances of every camera
  // that saw it.
  double minimum_depth_m{0.3};
  double maximum_depth_m{60.0};
  // A feature's projected residual is gated at this quantile of chi-square.
  double gate_normal_quantile{1.645};
  // Continuous-time IMU noise densities and bias random walks. The
  // accelerometer's is not the sensor's own: a tilt error of 0.2 degrees
  // leaks 0.03 m/s^2 of gravity into the horizontal acceleration. With the
  // sensor's 0.02 the filter believed the IMU over the pair, refused a
  // quarter of the features and measured every displacement 1.6 percent
  // short, on two recorded flights and both IMU streams; with 0.2 it refuses
  // 2 percent, the displacement ratio is 0.998, and the position error at
  // the goal of a 513 m flight is 0.7 m (r550).
  // The gyroscope's is its own, 1.0e-4 rad/s/sqrt(Hz): no camera observes the
  // heading, so between frames it is the gyroscope's, and a filter told the
  // gyroscope is ten times noisier lets every update's noise walk the
  // heading instead. With 1.0e-3 the heading ended five recorded flights 2 to
  // 4 degrees off and the position 1.6 to 2.1 m from the truth at a goal 62 m
  // from the start (r572, r575: the vehicle was acknowledged 1.97 and 2.31 m
  // from its goal); with 1.0e-4, within 1.1 degrees and 0.25 to 0.66 m.
  double gyro_noise_radps_sqrt_hz{1.0e-4};
  double accelerometer_noise_mps2_sqrt_hz{0.2};
  // A bias that may wander 3.5e-4 rad/s over a flight (2.0e-5) is a heading
  // that may drift 6 degrees; the recorded gyroscope holds 1.0e-4 rad/s.
  double gyro_bias_walk_radps2_sqrt_hz{2.0e-6};
  double accelerometer_bias_walk_mps3_sqrt_hz{1.0e-3};
  // Two samples farther apart than this are a hole in the stream (the
  // autopilot's IMU crosses a best-effort transport: r547 lost 0.52 s of it),
  // and over a hole the state's uncertainty grows by what the vehicle can do
  // unobserved: the recorded flights turn at up to 2.6 rad/s and accelerate
  // at up to 4 m/s^2.
  double maximum_imu_period_s{0.05};
  double unobserved_turn_rate_radps{2.6};
  double unobserved_acceleration_mps2{4.0};
  // The estimate is healthy while features corrected it within this long;
  // past it the IMU alone carries the state. A hole in the IMU stream longer
  // than this is not bridged at all: the state after it is what the vehicle
  // could have done unobserved, nothing in flight initialises the filter
  // again, and the estimate stays unhealthy for the rest of the flight. On
  // r720 and r723 a host frozen for seconds left holes of 1.9 and 3.6 s; the
  // filter came out at 17 m/s, refused every feature, published two frames
  // as healthy, and the autopilot, fusing them, reset by 26.6 and 6.0 m and
  // flew the vehicles into walls. Silence instead ends the autopilot's
  // external-vision fusion and leaves it its own failsafe.
  double maximum_unaided_s{1.0};
  // A frame with fewer features than this aids nothing. In the dark the
  // tracker follows a handful of points of the imager's own noise, which
  // stand still in the image: to a vehicle at rest they are consistent, pass
  // the gate and read as health. r933, landed in the dark, came back healthy
  // on six of them, took off again and was destroyed. A lit frame tracks 50
  // to 200.
  std::size_t minimum_frame_features{20U};
  // Nor is the estimate healthy while its velocity is this uncertain along
  // any direction: the flying filter holds 0.08 to 0.18 m/s there (the
  // acceptance series of 2026-09-27), and 31 m/s came out of r720's hole.
  double maximum_velocity_sigma_mps{1.0};
  // Roadmap item 17 stage 5, the ladder's second rung: past its unaided
  // timeout an estimate that is otherwise sound (not lost, its IMU whole,
  // its velocity within the bound) is still dead reckoning for this long, in
  // a declared mode the autopilot receives it in, so that the vehicle holds
  // through a dark stretch rather than lands blind. Replayed on a recorded
  // dark flight with its frames blanked (r779), the IMU alone drifted 0.2 to
  // 0.6 m horizontally in 5 to 10 s and 2 m in 20 s, and 2 to 8 m vertically
  // in 5 to 10 s: through the mode the filter holds the height the features
  // last gave, as the stopped vehicle does.
  double maximum_dead_reckoning_s{10.0};
  // The rotors' drag: the accelerometer's reading across the rotor axis is
  // the body's velocity there times this, whatever the attitude's error
  // (0.105 to 0.109 1/s forward and sideways, correlation 0.96, on the
  // recorded flights r575 and r576). Fused every frame, it gives a dark
  // stretch a velocity the IMU's integration does not have: holding on dead
  // reckoning the vehicle moved 0.2 to 0.6 m/s in truth and met walls a
  // metre away (r927, r932). Zero fuses nothing. The coefficient is the
  // airframe's (its rotors, its mass, its hover thrust): another vehicle
  // needs its own, fitted as the accelerometer's reading across the rotor
  // axis against the true body velocity on recorded flights. 0.118 since
  // 2026-10-25 (roadmap item 31): through the void the velocity is this
  // model's alone, and over four crossings of 27 to 32 s at 1.6 to 1.9 m/s
  // the estimate ran 8 to 13 percent fast along the track (r2175 to r2178),
  // a coefficient 11 percent low at that speed; the fit of r575 and r576,
  // 0.106, had a residual of 0.036 m/s^2, 0.34 m/s, which could not see it.
  double rotor_drag_1ps{0.118};
  // The same at the open sky's speed (specification K101): over 9 m/s the
  // reading is the body's velocity times 0.109 1/s (0.108, 0.110 and 0.106
  // at 9 to 12, 12 to 14 and 14 to 17 m/s over seven flights against the
  // truth, r4660 to r4665 and r4688; tools/rotor_drag_fit.py). A reading
  // beyond the slow model's 0.5 m/s^2 is read with it; zero leaves such a
  // reading out. The airframe's, as the other.
  double fast_rotor_drag_1ps{0.109};
  // Where the accelerometer stands from the centre of mass, in the body's
  // forward-right-down frame (specification K103). The drag is the centre of
  // mass's; at the accelerometer the body's turning adds its own
  // acceleration, the angular acceleration and the rate across this lever,
  // and through a swing of the pitch of 20 degrees at 1.2 s the reading
  // across the rotor axis stood 2.2 m/s of velocity from the truth (r4867:
  // the drag model's residual 0.22 m/s^2 against 0.03 in level flight,
  // correlation 0.95 with the angular acceleration). The airframe's, from
  // its masses: the accelerometer at the body's origin, the lidar's 0.37 kg
  // 0.12 m ahead of it and 0.30 m over it and the rotors 0.06 m over it, in
  // 2.43 kg. Zero takes nothing out.
  Eigen::Vector3d accelerometer_from_mass_centre_m{-0.018, 0.0, 0.048};
  // The magnetometer's heading as a prior on the yaw (roadmap item 39 stage
  // 3, item 40): no feature observes the heading, and it drifted 0.2 to 2.3
  // degrees a flight under the imperfections profile (K52).
  bool magnetic_heading{true};
  // What the declared initial pose and the alignment at rest are worth.
  double initial_tilt_sigma_rad{0.02};
  double initial_heading_sigma_rad{1.0e-3};
  double initial_position_sigma_m{1.0e-3};
  double initial_velocity_sigma_mps{0.05};
  // The gyroscope bias is the mean of the samples at rest, known to their
  // scatter over the root of their number, and no better than this floor.
  double minimum_gyro_bias_sigma_radps{3.0e-5};
  double initial_accelerometer_bias_sigma_mps2{0.1};
  double gravity_mps2{9.80665};
};

// A cloned pose: the body at a frame's stamp as the filter now holds it.
struct VisualInertialClonePose {
  Eigen::Vector3d position_ned_m{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond body_to_ned{Eigen::Quaterniond::Identity()};
};

struct VisualInertialEstimate {
  std::int64_t stamp_ns{0};
  Eigen::Vector3d position_ned_m{Eigen::Vector3d::Zero()};
  // Hamilton quaternion rotating the body FRD frame into NED.
  Eigen::Quaterniond body_to_ned{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d velocity_ned_mps{Eigen::Vector3d::Zero()};
  Eigen::Vector3d gyro_bias_radps{Eigen::Vector3d::Zero()};
  Eigen::Vector3d accelerometer_bias_mps2{Eigen::Vector3d::Zero()};
  Eigen::Vector3d position_variance_m2{Eigen::Vector3d::Zero()};
  // About the NED axes: the third is the heading.
  Eigen::Vector3d orientation_variance_rad2{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity_variance_m2ps2{Eigen::Vector3d::Zero()};
  // What the filter still allows the accelerometer bias: a bias held wide
  // keeps the velocity wide with it over the clone window.
  Eigen::Vector3d accelerometer_bias_variance_m2ps4{Eigen::Vector3d::Zero()};
  bool healthy{false};
  // Past the unaided timeout and inside the dead reckoning that follows it.
  bool dead_reckoning{false};
  // In the void (roadmap item 31, specification K46): past the unaided
  // timeout under a void frame, a frame the pair judged empty to the light's
  // reach under a sound light (observeVoid). The state is what dead reckoning
  // makes of it, with the height held and the drag fused, but the void is a
  // measurement of emptiness, not a loss of sight: the dead-reckoning budget
  // does not run through it, and it ends with the first aided frame or with
  // the witness gone (a failed light is dead reckoning from that moment).
  bool in_void{false};
  // Lost in a hole of the IMU stream longer than the unaided timeout, or past
  // the dead reckoning: silent until initialised again in flight (K28).
  bool lost{false};
  // How long since features last corrected the estimate.
  double unaided_s{0.0};
  // How far behind the frame the last IMU sample was when the frame was
  // taken in; the propagation held the last sample over that interval.
  std::int64_t imu_lag_ns{0};
  std::size_t clones{0U};
  std::size_t tracked_features{0U};
  // Features this frame's update: offered, refused by triangulation,
  // refused by the gate, and used.
  std::size_t candidate_features{0U};
  std::size_t untriangulated_features{0U};
  std::size_t gated_features{0U};
  std::size_t used_features{0U};
  // Root mean square of the used residuals in observation deviations;
  // about one when the noise model fits.
  double residual_rms_sigma{0.0};
  // The standard deviation of the velocity along its least certain
  // direction. Features constrain the velocity in every direction they give
  // parallax in; along one they do not, only the accelerometer holds it and
  // this grows.
  double weakest_velocity_sigma_mps{0.0};
  // The magnetometer's heading prior on this frame (roadmap item 40): its
  // innovation, NaN where no reading was fused, and the age of the reading it
  // took at the frame's stamp (negative: a reading after it).
  double magnetic_innovation_rad{std::numeric_limits<double>::quiet_NaN()};
  std::int64_t magnetic_reading_age_ns{0};
  // Since the estimator began: the rotors' drag readings fused (K21), those
  // of them read at a fast flight's coefficient (K101), and the frames the
  // barometer's height was fused on (K58).
  std::uint64_t drag_readings_fused{0U};
  std::uint64_t fast_drag_readings_fused{0U};
  std::uint64_t height_priors_fused{0U};
};

class VisualInertialOdometry {
public:
  explicit VisualInertialOdometry(const VisualInertialOdometryConfig& config);
  ~VisualInertialOdometry();
  VisualInertialOdometry(const VisualInertialOdometry&) = delete;
  VisualInertialOdometry& operator=(const VisualInertialOdometry&) = delete;

  // The declared initial pose: where the vehicle stands and which way it
  // faces, in NED, at the stamp. Roll, pitch and the gyroscope bias come from
  // the IMU samples seen at rest before it.
  void initialize(std::int64_t stamp_ns, const Eigen::Vector3d& position_ned_m,
                  double heading_rad);
  [[nodiscard]] bool initialized() const noexcept;

  // Specification K28: a filter lost in a hole of its IMU stream starts
  // again in flight at the pose and velocity given, which the caller took
  // from the autopilot's own estimate, the pose registered against the
  // long-lived map, with a wide uncertainty about them; the biases stay.
  // The IMU samples before the stamp are dropped, the clones and tracks
  // with them; the pose given is the restart's fix, and the estimate is
  // healthy from it for the unaided second, as after any update.
  void reinitialize(std::int64_t stamp_ns, const Eigen::Vector3d& position_ned_m,
                    const Eigen::Vector3d& velocity_ned_mps,
                    const Eigen::Quaterniond& body_to_ned);
  [[nodiscard]] bool lost() const noexcept;

  void addImu(const VisualInertialImuSample& sample);
  // The barometer's height, in metres up from any origin: through a dark
  // stretch the filter holds its height to the change the barometer saw.
  void addBarometricHeight(double height_m);
  // The magnetometer's field at its stamp in the body frame (forward, right,
  // down), in any unit: its direction in the world is the heading's prior.
  void addMagneticField(std::int64_t stamp_ns, const Eigen::Vector3d& field_body);

  // An absolute position in the estimator's NED frame with its standard
  // deviation per axis, fused at the filter's current time (the satellite
  // fix the open sky gives, roadmap item 39, when its trust is measured:
  // visual_inertial_gnss.cpp). Nothing before the estimator is initialized.
  // `unaided_drift_m` is the drift the filter accrued while no absolute
  // position was fused (the input's allowance, 4 percent of the path): it
  // inflates the position's variance before the update, so that the fix
  // pulls the estimate as far as that drift allows — against its own 0.06 m
  // the filter moved 1 percent of a 3.8 m residual per fix and the trust
  // flapped once a minute (r2648).
  void addAbsolutePosition(const Eigen::Vector3d& position_ned_m,
                           const Eigen::Vector3d& sigma_m,
                           double unaided_drift_m = 0.0);

  // The velocity of a fix the trust law admits, fused as the position is: a
  // filter that flies a turn and a climb-out in the dark on its inertia alone
  // carried 2.4 to 2.8 m/s of velocity error where the fix's own velocity was
  // true, and then read that fix as the liar (specification K56).
  void addAbsoluteVelocity(const Eigen::Vector3d& velocity_ned_mps, double sigma_mps);

  // The pair's judgment of its latest frame (specification K46): a void
  // frame, empty to the light's reach under a sound light, or not. Read at
  // the next frame while younger than 0.6 s (a few periods of the pair).
  void observeVoid(std::int64_t stamp_ns, bool void_frame);

  // One frame of the pair at `stamp_ns`, on the IMU's clock. The IMU samples
  // up to the stamp must have been added: the frame's pose is cloned where
  // the propagation stands.
  [[nodiscard]] VisualInertialEstimate
  addFrame(std::int64_t stamp_ns,
           const std::vector<StereoFeatureObservation>& observations);

  // The last frame's estimate carried to `stamp_ns` through the IMU samples
  // received since; the filter is not advanced. The pair gives a pose 7.5
  // times a second, and the autopilot ends its external-vision fusion after
  // 200 ms without one: a single late frame would end it, so the poses
  // between frames come from here.
  [[nodiscard]] VisualInertialEstimate predicted(std::int64_t stamp_ns) const;

  // The cloned pose of the frame at `stamp_ns`, while the clone is kept.
  [[nodiscard]] std::optional<VisualInertialClonePose>
  clonePose(std::int64_t stamp_ns) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace drone_city_nav
