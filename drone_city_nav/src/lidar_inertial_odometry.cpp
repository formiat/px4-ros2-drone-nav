#include "drone_city_nav/lidar_inertial_odometry.hpp"

#include "drone_city_nav/point_plane_map_3d.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <limits>
#include <numbers>
#include <vector>

#include "lidar_inertial_submap.hpp"

namespace drone_city_nav {

namespace {

using Matrix6d = Eigen::Matrix<double, 6, 6>;
using lidar_inertial_submap::expSmallAngle;
using lidar_inertial_submap::Keyframe;
using lidar_inertial_submap::logRotation;
using lidar_inertial_submap::registerScan;
using lidar_inertial_submap::Submap;
using lidar_inertial_submap::thinScan;

// The measurement variance of an axis the registration could not observe.
constexpr double kUnobservedVarianceM2{1.0e6};
// The rotors' drag is read from an accelerometer reading across the rotor
// axis that drag can give, the drag of the speed profile's 10 m/s and a
// fifth: a body that rests on a surface reads the surface there (2.3 m/s^2
// on a slope of 12 degrees, specification K13).
constexpr double kMaximumRotorDragMps2{1.2};
// The outside height's deviation as the measurement along a degenerate axis
// that climbs, a scan's: the barometer's quarter of a metre a sample and
// what stays for seconds (0.1 m at a stand, 0.2 to 0.4 at 4 to 5 m/s by the
// truth of r5112's record).
constexpr double kHeightDeviationM{0.5};

// The heights the barometer's datum needs before the height prior begins
// (half a second of the simulated 50 Hz; the noise of a quarter of a metre a
// sample falls to 5 cm), and the motion of the pose that closes the datum.
constexpr std::size_t kHeightDatumSamples{25U};
constexpr double kHeightDatumMotionM{0.05};

// The horizontal direction of a field of the body in the frame of the
// attitude (NED): the turn from the frame's x toward its y.
[[nodiscard]] double fieldDirection(const Eigen::Quaterniond& body_to_ned,
                                    const Eigen::Vector3d& field_frd) {
  const Eigen::Vector3d field = body_to_ned * field_frd;
  return std::atan2(field.y(), field.x());
}

} // namespace

// A scan too large for the period is thinned coarser, not sampled: a sampled
// scan leaves holes in the submap where a normal cannot be fitted.
std::vector<Eigen::Vector3d>
thinLidarScan(const std::vector<Eigen::Vector3d>& points_body,
              const LidarInertialOdometryConfig& config) {
  LidarInertialOdometryConfig thinning = config;
  std::vector<Eigen::Vector3d> thinned = thinScan(points_body, thinning);
  while (config.maximum_scan_points > 0U &&
         thinned.size() > config.maximum_scan_points) {
    thinning.scan_voxel_m *= 1.25;
    thinned = thinScan(points_body, thinning);
  }
  return thinned;
}

struct LidarInertialOdometry::Impl {
  explicit Impl(const LidarInertialOdometryConfig& config_in)
      : config(config_in),
        submap(config) {
  }

  // The attitudes and the covariance first, the flags last: the aligned
  // members between the flags cost 40 bytes of padding.
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};
  Eigen::Quaterniond last_keyframe_rotation{Eigen::Quaterniond::Identity()};
  Matrix6d covariance{Matrix6d::Identity() * 0.01};
  LidarInertialOdometryConfig config;
  Submap submap;
  double heading_rad{0.0};
  // Accelerometer and gyroscope samples seen before the first scan, for the
  // level and the bias the vehicle shows at rest.
  Eigen::Vector3d rest_accelerometer_sum{Eigen::Vector3d::Zero()};
  Eigen::Vector3d rest_gyro_sum{Eigen::Vector3d::Zero()};
  std::size_t rest_samples{0U};
  std::deque<LidarInertialImuSample> rest_imu;
  // The state at the last scan: what every later IMU sample is integrated
  // from, so a scan's starting guess is the state at the scan's own stamp.
  std::int64_t stamp_ns{0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d gyro_bias{Eigen::Vector3d::Zero()};
  Eigen::Vector3d accelerometer_bias{Eigen::Vector3d::Zero()};
  // What the accelerometer reads across the rotor axis beyond the rotors'
  // drag, learned while every axis is observed.
  Eigen::Vector2d rotor_drag_offset{Eigen::Vector2d::Zero()};
  // What the pose's z stands beyond the outside height's, learned while
  // every axis is observed.
  double height_offset_m{0.0};
  // The outside level, when one is observed (observeAttitude).
  std::int64_t attitude_stamp_ns{0};
  // The outside velocity of the body, when one is observed
  // (observeBodyVelocity).
  bool has_body_velocity{false};
  std::int64_t body_velocity_stamp_ns{0};
  Eigen::Vector3d body_velocity{Eigen::Vector3d::Zero()};
  // The outside height (observeHeight) and its datum: the mean of the
  // height plus the pose's z (NED, so the height the pose itself stands at
  // taken off) over the rest, for as long as the pose stays where the first
  // height found it. A datum from the moment of the first scan alone (25 to
  // 50 samples) was 0.05 m uncertain and held r2148 0.09 m high for the
  // whole flight; the rest before the takeoff is some 25 s.
  std::int64_t height_stamp_ns{0};
  double height_m{std::numeric_limits<double>::quiet_NaN()};
  double height_datum_sum_m{0.0};
  std::size_t height_datum_samples{0U};
  Eigen::Vector3d height_datum_position{Eigen::Vector3d::Zero()};
  // The outside heading (observeMagneticField): the newest field, and the
  // datum of its horizontal direction in the frame, summed as a unit vector
  // while the pose stays where the first reading found it.
  std::int64_t field_stamp_ns{0};
  Eigen::Vector3d field{Eigen::Vector3d::Zero()};
  Eigen::Vector2d field_datum_sum{Eigen::Vector2d::Zero()};
  std::size_t field_datum_samples{0U};
  Eigen::Vector3d field_datum_position{Eigen::Vector3d::Zero()};
  bool field_datum_open{true};
  std::deque<LidarInertialImuSample> imu;
  std::int64_t last_imu_stamp_ns{0};
  Eigen::Vector3d last_keyframe_position{Eigen::Vector3d::Zero()};
  // The last scan that registered: where the estimate returns to when a
  // scan fails, carried forward at that velocity.
  std::int64_t registered_stamp_ns{0};
  Eigen::Vector3d registered_position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d registered_velocity{Eigen::Vector3d::Zero()};
  // The flags: initialised, levelled; the outside level and height seen,
  // the height's datum open; a keyframe, a registered scan, holding; the
  // last registered scan left an axis to the IMU.
  bool initialized{false};
  bool attitude_levelled{false};
  bool has_attitude{false};
  bool has_height{false};
  bool height_datum_open{true};
  bool has_keyframe{false};
  bool has_registered{false};
  bool holding{false};
  bool axis_carried{false};
  // The degenerate axis of the last registered scan when it had one alone.
  Eigen::Vector3d carried_direction{Eigen::Vector3d::Zero()};
  // The stamp of the first scan of the run of scans with a degenerate axis
  // the estimate is in; zero outside one.
  std::int64_t degenerate_since_ns{0};

  struct Propagated {
    std::int64_t stamp_ns{0};
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  };

  // The state integrated through the IMU samples up to `target_stamp_ns`.
  // While holding, only the attitude follows the gyroscope. The interval
  // ends at the target itself: the stretch after the last sample before it
  // is integrated with the sample that spans it, or with the last sample
  // when none has arrived yet. Stopping at that last sample dropped up to a
  // transport period of every scan interval, and on r381 the velocity made
  // up for the missing motion at 1.12 times the scans' own and scattered
  // 0.55 m/s rms about it.
  [[nodiscard]] Propagated propagateTo(const std::int64_t target_stamp_ns) const {
    Propagated state{.stamp_ns = stamp_ns,
                     .position = position,
                     .rotation = rotation,
                     .velocity = velocity};
    const auto integrate = [this, &state](const LidarInertialImuSample& sample,
                                          const std::int64_t until_ns) {
      const double dt = 1.0e-9 * static_cast<double>(until_ns - state.stamp_ns);
      if (dt <= 0.5) {
        const Eigen::Vector3d rate = sample.gyro_radps - gyro_bias;
        state.rotation = (state.rotation * expSmallAngle(rate * dt)).normalized();
        if (!holding) {
          const Eigen::Vector3d acceleration =
              state.rotation * (sample.accelerometer_mps2 - accelerometer_bias) +
              Eigen::Vector3d{0.0, 0.0, config.gravity_mps2};
          state.position += state.velocity * dt + 0.5 * acceleration * dt * dt;
          state.velocity += acceleration * dt;
        }
      }
      state.stamp_ns = until_ns;
    };
    const LidarInertialImuSample* last = nullptr;
    for (const LidarInertialImuSample& sample : imu) {
      if (state.stamp_ns >= target_stamp_ns) {
        break;
      }
      if (sample.stamp_ns <= state.stamp_ns) {
        last = &sample;
        continue;
      }
      integrate(sample, std::min(sample.stamp_ns, target_stamp_ns));
      last = &sample;
    }
    if (last != nullptr && state.stamp_ns < target_stamp_ns) {
      integrate(*last, target_stamp_ns);
    }
    return state;
  }

  // The mean accelerometer reading of the samples after the last scan's
  // state up to `until_ns`; false when there is none.
  [[nodiscard]] bool meanAccelerometer(const std::int64_t until_ns,
                                       Eigen::Vector3d& mean) const {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    std::size_t count = 0U;
    for (const LidarInertialImuSample& sample : imu) {
      if (sample.stamp_ns > stamp_ns && sample.stamp_ns <= until_ns) {
        sum += sample.accelerometer_mps2;
        ++count;
      }
    }
    if (count == 0U) {
      return false;
    }
    mean = sum / static_cast<double>(count);
    return true;
  }

  void dropImuUpTo(const std::int64_t target_stamp_ns) {
    while (!imu.empty() && imu.front().stamp_ns <= target_stamp_ns) {
      imu.pop_front();
    }
  }

  [[nodiscard]] Eigen::Vector3d carriedPosition(const std::int64_t at_stamp_ns) const {
    const double dt =
        std::max(0.0, 1.0e-9 * static_cast<double>(at_stamp_ns - registered_stamp_ns));
    return registered_position + registered_velocity * std::min(dt, 2.0);
  }

  // The level from the accelerometer at rest: the measured specific force
  // is minus gravity in the body frame, so the rotation that takes it to
  // straight up gives roll and pitch; the heading is the declared one.
  // The rest is the second before the levelling scan: a rest reaching back
  // to the first sample seen levelled a flight and its replay, whose bag
  // reaches further back, on different rests.
  static constexpr std::int64_t kRestWindowNs{1'000'000'000};

  void levelFromRest(const std::int64_t scan_stamp_ns) {
    // The rest's samples of the window before the scan alone; the rest go on
    // to the propagation. Summed as they arrived, two flights with the same
    // seeds levelled on different rests (r2881, r2883).
    for (const LidarInertialImuSample& sample : rest_imu) {
      if (sample.stamp_ns > scan_stamp_ns) {
        imu.push_back(sample);
        continue;
      }
      if (sample.stamp_ns <= scan_stamp_ns - kRestWindowNs) {
        continue;
      }
      rest_accelerometer_sum += sample.accelerometer_mps2;
      rest_gyro_sum += sample.gyro_radps;
      ++rest_samples;
    }
    rest_imu.clear();
    if (rest_samples == 0U) {
      rotation =
          Eigen::Quaterniond{Eigen::AngleAxisd{heading_rad, Eigen::Vector3d::UnitZ()}};
      attitude_levelled = true;
      return;
    }
    const Eigen::Vector3d rest_mean =
        rest_accelerometer_sum / static_cast<double>(rest_samples);
    // The gravity the IMU itself measures at rest, when it is one: the world's
    // 9.8 against the constant's 9.80665 is 0.0067 m/s^2 of vertical
    // acceleration the propagation would otherwise carry every second.
    if (std::abs(rest_mean.norm() - config.gravity_mps2) < 0.3) {
      config.gravity_mps2 = rest_mean.norm();
    }
    const Eigen::Vector3d body_up = rest_mean.normalized();
    const Eigen::Vector3d ned_up{0.0, 0.0, -1.0};
    const Eigen::Quaterniond tilt = Eigen::Quaterniond::FromTwoVectors(body_up, ned_up);
    const Eigen::Quaterniond heading{
        Eigen::AngleAxisd{heading_rad, Eigen::Vector3d::UnitZ()}};
    rotation = (heading * tilt).normalized();
    gyro_bias = rest_gyro_sum / static_cast<double>(rest_samples);
    attitude_levelled = true;
  }
};

LidarInertialOdometry::LidarInertialOdometry(const LidarInertialOdometryConfig& config)
    : impl_(std::make_unique<Impl>(config)) {
}

LidarInertialOdometry::~LidarInertialOdometry() = default;

void LidarInertialOdometry::initialize(const std::int64_t stamp_ns,
                                       const Eigen::Vector3d& position_ned_m,
                                       const double heading_rad) {
  impl_->initialized = true;
  impl_->attitude_levelled = false;
  impl_->stamp_ns = stamp_ns;
  impl_->position = position_ned_m;
  impl_->heading_rad = heading_rad;
  impl_->velocity.setZero();
  impl_->rotation =
      Eigen::Quaterniond{Eigen::AngleAxisd{heading_rad, Eigen::Vector3d::UnitZ()}};
  impl_->imu.clear();
}

bool LidarInertialOdometry::initialized() const noexcept {
  return impl_->initialized;
}

void LidarInertialOdometry::addImu(const LidarInertialImuSample& sample) {
  Impl& impl = *impl_;
  if (!impl.initialized) {
    return;
  }
  impl.last_imu_stamp_ns = std::max(impl.last_imu_stamp_ns, sample.stamp_ns);
  if (!impl.attitude_levelled) {
    if (impl.rest_imu.empty() || sample.stamp_ns > impl.rest_imu.back().stamp_ns) {
      impl.rest_imu.push_back(sample);
    }
    return;
  }
  impl.imu.push_back(sample);
  // Five seconds of samples is more than any scan gap the estimator bridges.
  while (!impl.imu.empty() &&
         sample.stamp_ns - impl.imu.front().stamp_ns > 5'000'000'000LL) {
    impl.imu.pop_front();
  }
}

void LidarInertialOdometry::observeAttitude(const std::int64_t stamp_ns,
                                            const Eigen::Quaterniond& body_to_ned) {
  Impl& impl = *impl_;
  impl.has_attitude = true;
  impl.attitude_stamp_ns = stamp_ns;
  impl.attitude = body_to_ned.normalized();
}

void LidarInertialOdometry::observeBodyVelocity(
    const std::int64_t stamp_ns, const Eigen::Vector3d& velocity_frd_mps) {
  Impl& impl = *impl_;
  if (!velocity_frd_mps.allFinite()) {
    return;
  }
  impl.has_body_velocity = true;
  impl.body_velocity_stamp_ns = stamp_ns;
  impl.body_velocity = velocity_frd_mps;
}

void LidarInertialOdometry::observeMagneticField(const std::int64_t stamp_ns,
                                                 const Eigen::Vector3d& field_frd) {
  Impl& impl = *impl_;
  if (!field_frd.allFinite() || !(field_frd.norm() > 0.0)) {
    return;
  }
  impl.field = field_frd;
  impl.field_stamp_ns = stamp_ns;
  // The datum is read through the pose's attitude, which a registered scan
  // has given: the rest after the first scan, until the pose leaves it.
  if (!impl.field_datum_open || !impl.has_registered) {
    return;
  }
  if (impl.field_datum_samples == 0U) {
    impl.field_datum_position = impl.position;
  } else if ((impl.position - impl.field_datum_position).norm() > kHeightDatumMotionM) {
    impl.field_datum_open = false;
    return;
  }
  const double direction = fieldDirection(impl.rotation, field_frd);
  impl.field_datum_sum += Eigen::Vector2d{std::cos(direction), std::sin(direction)};
  ++impl.field_datum_samples;
}

void LidarInertialOdometry::observeHeight(const std::int64_t stamp_ns,
                                          const double height_up_m) {
  Impl& impl = *impl_;
  if (!std::isfinite(height_up_m)) {
    return;
  }
  impl.height_m = height_up_m;
  impl.has_height = true;
  impl.height_stamp_ns = stamp_ns;
  if (!impl.height_datum_open) {
    return;
  }
  if (impl.height_datum_samples == 0U) {
    impl.height_datum_position = impl.position;
  } else if ((impl.position - impl.height_datum_position).norm() >
             kHeightDatumMotionM) {
    // The pose left the rest: the datum is closed on what it has.
    impl.height_datum_open = false;
    return;
  }
  impl.height_datum_sum_m += height_up_m + impl.position.z();
  ++impl.height_datum_samples;
}

LidarInertialEstimate
LidarInertialOdometry::addScan(const std::int64_t stamp_ns,
                               const std::vector<Eigen::Vector3d>& points_body) {
  Impl& impl = *impl_;
  LidarInertialEstimate estimate;
  estimate.stamp_ns = stamp_ns;
  if (!impl.initialized) {
    return estimate;
  }
  if (!impl.attitude_levelled) {
    const std::size_t rest_before = static_cast<std::size_t>(
        std::count_if(impl.rest_imu.begin(), impl.rest_imu.end(),
                      [stamp_ns](const LidarInertialImuSample& sample) {
                        return sample.stamp_ns <= stamp_ns &&
                               sample.stamp_ns > stamp_ns - Impl::kRestWindowNs;
                      }));
    if (rest_before < impl.config.minimum_rest_samples) {
      // Not yet half a second of rest to level by: this scan is let go.
      estimate.healthy = false;
      return estimate;
    }
    impl.levelFromRest(stamp_ns);
    impl.stamp_ns = stamp_ns;
  }
  const std::vector<Eigen::Vector3d> thinned = thinLidarScan(points_body, impl.config);
  estimate.scan_points = thinned.size();
  estimate.imu_lag_ns = stamp_ns - impl.last_imu_stamp_ns;

  // The starting guess: the last scan's state carried through the IMU to
  // this scan's stamp, or, after a lost scan, the last registered pose
  // carried at its velocity.
  const Impl::Propagated propagated = impl.propagateTo(stamp_ns);
  const Eigen::Quaterniond prior_rotation = propagated.rotation;
  const Eigen::Vector3d prior_position = impl.holding && impl.has_registered
                                             ? impl.carriedPosition(stamp_ns)
                                             : propagated.position;
  const double interval_s =
      impl.has_registered && stamp_ns > impl.registered_stamp_ns
          ? 1.0e-9 * static_cast<double>(stamp_ns - impl.registered_stamp_ns)
          : 0.0;
  bool healthy = false;
  Eigen::Vector3d corrected_position = prior_position;
  Eigen::Quaterniond corrected_rotation = prior_rotation;
  // Where the scan itself registered: along the axes the registration
  // observed its own position, along the others the filter's. The submap is
  // built at this pose, so the map follows what the scans saw and not the
  // filter's blend of them with the IMU.
  Eigen::Vector3d keyframe_position = prior_position;
  Eigen::Vector3d corrected_velocity = propagated.velocity;
  // Whether a degenerate axis of this scan took a velocity along itself: the
  // outside source's or the rotors' drag's.
  bool axis_held = false;
  Eigen::Vector3d carried_direction = Eigen::Vector3d::Zero();
  if (impl.submap.empty()) {
    healthy = !thinned.empty();
    estimate.matched_fraction = healthy ? 1.0 : 0.0;
  } else {
    const auto assess = [&impl,
                         &thinned](const PointPlaneRegistration3D& registration) {
      const double matched_points =
          registration.matched_fraction * static_cast<double>(thinned.size());
      return registration.converged &&
             (registration.matched_fraction >= impl.config.minimum_matched_fraction ||
              matched_points >=
                  static_cast<double>(impl.config.minimum_matched_points)) &&
             registration.residual_rms_m <= impl.config.maximum_residual_rms_m;
    };
    const bool level_fresh =
        impl.has_attitude && impl.config.tilt_prior_share > 0.0 &&
        std::llabs(stamp_ns - impl.attitude_stamp_ns) <=
            static_cast<std::int64_t>(impl.config.maximum_attitude_age_s * 1.0e9);
    // While an axis rides the IMU the outside level is taken about that axis
    // alone. Across it the autopilot's level rests on the velocity this
    // estimate gives it along the axis, the level's own integral (r5112: the
    // level 2.4 degrees off along a tunnel, the velocity 5 m/s), and the
    // scans hold the level against the map. About it the velocity is the
    // observed one and the scans hold little: a tunnel is nearly the same
    // turned about its axis (r5191: the level 0.9 to 2.2 degrees off about
    // the axis within eight seconds, the autopilot's within 0.16; the
    // gravity that leaked went into the accelerometer's bias, and a turn of
    // the heading laid that bias along the axis).
    const bool level_about_axis =
        impl.axis_carried && impl.carried_direction.head<2>().norm() > 0.5;
    const Eigen::Quaterniond* tilt_prior =
        level_fresh && (!impl.axis_carried || level_about_axis) ? &impl.attitude
                                                                : nullptr;
    const Eigen::Vector3d tilt_about =
        level_about_axis ? impl.carried_direction : Eigen::Vector3d::Zero();
    // The barometer's height against its datum, as the pose's z in NED (down).
    const bool height_datum_known = impl.height_datum_samples >= kHeightDatumSamples;
    const double height_prior_z =
        height_datum_known
            ? impl.height_datum_sum_m / static_cast<double>(impl.height_datum_samples) -
                  impl.height_m
            : 0.0;
    const bool height_read =
        impl.has_height && height_datum_known && impl.config.height_prior_share > 0.0 &&
        std::llabs(stamp_ns - impl.height_stamp_ns) <=
            static_cast<std::int64_t>(impl.config.maximum_height_age_s * 1.0e9);
    const bool height_fresh =
        height_read && std::abs(height_prior_z - prior_position.z()) <=
                           impl.config.maximum_height_innovation_m;
    const double* height_prior = height_fresh ? &height_prior_z : nullptr;
    // The magnetometer's heading (specification K133): the field's direction
    // through the prior attitude stands off its direction at rest by what the
    // pose's heading is off; the heading less that is the outside heading. A
    // field turned farther than a disturbed one's bound is left out.
    double heading_prior_yaw{0.0};
    bool heading_read{false};
    if (impl.field_datum_samples >= kHeightDatumSamples &&
        impl.config.heading_prior_share > 0.0 &&
        std::llabs(stamp_ns - impl.field_stamp_ns) <=
            static_cast<std::int64_t>(impl.config.maximum_field_age_s * 1.0e9)) {
      const double turn = std::remainder(
          fieldDirection(prior_rotation, impl.field) -
              std::atan2(impl.field_datum_sum.y(), impl.field_datum_sum.x()),
          2.0 * std::numbers::pi);
      if (std::abs(turn) <= impl.config.maximum_field_turn_rad) {
        const Eigen::Matrix3d turned = prior_rotation.toRotationMatrix();
        heading_prior_yaw = std::atan2(turned(1, 0), turned(0, 0)) - turn;
        heading_read = true;
      }
    }
    const double* heading_prior = heading_read ? &heading_prior_yaw : nullptr;
    estimate.heading_held = heading_read;
    estimate.level_held = tilt_prior != nullptr;
    estimate.height_held = height_prior != nullptr;
    PointPlaneRegistration3D registration =
        registerScan(impl.submap, thinned, prior_position, prior_rotation, impl.config,
                     impl.config.maximum_correspondence_m, 1, tilt_prior, tilt_about,
                     height_prior, heading_prior);
    healthy = assess(registration);
    if (!healthy && impl.has_registered) {
      // The recovery searches one ring of cells further than the update and
      // accepts correspondences up to the widened distance. Until 2026-10-10
      // the widened distance never reached the search and the search's reach
      // was the update's, so the recovery registered as the update did from
      // another prior (technical_debt.md, Localization).
      constexpr std::int32_t kRecoverySearchRingCells{2};
      const PointPlaneRegistration3D recovered =
          registerScan(impl.submap, thinned, impl.carriedPosition(stamp_ns),
                       prior_rotation, impl.config,
                       impl.config.maximum_correspondence_m *
                           impl.config.recovery_correspondence_factor,
                       kRecoverySearchRingCells, tilt_prior, tilt_about, height_prior,
                       heading_prior);
      if (assess(recovered)) {
        registration = recovered;
        healthy = true;
      }
    }
    estimate.matched_fraction = registration.matched_fraction;
    estimate.residual_rms_m = registration.residual_rms_m;
    estimate.information_per_point = registration.information_per_point;
    estimate.iterations = registration.iterations;
    if (healthy) {
      // The measurement: the registered position, with the variance the
      // registration's information gives along each axis it observed and
      // the degenerate variance along an axis it could not.
      const Eigen::Matrix3d translational =
          registration.information.bottomRightCorner<3, 3>();
      const double matched_points = std::max(
          1.0, registration.matched_fraction * static_cast<double>(thinned.size()));
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver{translational};
      const double residual_variance =
          std::max(1.0e-4, registration.residual_rms_m * registration.residual_rms_m);
      // The prior: the IMU's motion since the last registered scan, with the
      // uncertainty white acceleration noise adds over that interval.
      const double interval = std::max(0.0, interval_s);
      Matrix6d transition = Matrix6d::Identity();
      transition.topRightCorner<3, 3>() = interval * Eigen::Matrix3d::Identity();
      const double acceleration_variance =
          impl.config.acceleration_noise_mps2 * impl.config.acceleration_noise_mps2;
      Matrix6d process = Matrix6d::Zero();
      process.topLeftCorner<3, 3>() = acceleration_variance * std::pow(interval, 4) /
                                      4.0 * Eigen::Matrix3d::Identity();
      process.topRightCorner<3, 3>() = acceleration_variance * std::pow(interval, 3) /
                                       2.0 * Eigen::Matrix3d::Identity();
      process.bottomLeftCorner<3, 3>() = process.topRightCorner<3, 3>();
      process.bottomRightCorner<3, 3>() =
          acceleration_variance * interval * interval * Eigen::Matrix3d::Identity();
      const Matrix6d prior_covariance =
          transition * impl.covariance * transition.transpose() + process;
      Eigen::Matrix3d measurement_covariance = Eigen::Matrix3d::Zero();
      Eigen::Matrix3d observed = Eigen::Matrix3d::Zero();
      Eigen::Matrix3d degenerate = Eigen::Matrix3d::Zero();
      for (int axis = 0; axis < 3; ++axis) {
        const Eigen::Vector3d direction = solver.eigenvectors().col(axis);
        const double information = solver.eigenvalues()(axis);
        // An axis the registration could not observe carries no measurement:
        // the registration slides freely along it, and any finite variance
        // there lets that slide pull the prior along. Neither does an axis
        // whose registered position lies beyond the gate of the prior and
        // the measurement's own spread: a registration that slid along a
        // weak axis into another fit.
        double variance = kUnobservedVarianceM2;
        if (information / matched_points < impl.config.minimum_information_per_point) {
          ++estimate.degenerate_axes;
          degenerate.col(axis) = direction;
          carried_direction =
              estimate.degenerate_axes == 1U ? direction : Eigen::Vector3d::Zero();
        } else {
          const double observed_variance =
              std::max(residual_variance / information,
                       impl.config.minimum_position_variance_m2);
          const double along = direction.dot(registration.position - prior_position);
          const double spread =
              direction.dot(prior_covariance.topLeftCorner<3, 3>() * direction) +
              observed_variance;
          if (along * along > impl.config.innovation_gate_sigma *
                                  impl.config.innovation_gate_sigma * spread) {
            ++estimate.gated_axes;
          } else {
            variance = observed_variance;
            observed += direction * direction.transpose();
          }
        }
        measurement_covariance += variance * direction * direction.transpose();
      }
      const Eigen::Vector3d prior_velocity =
          impl.holding ? impl.registered_velocity : propagated.velocity;
      // The Kalman step on the position measurement.
      const Eigen::Matrix3d innovation_covariance =
          prior_covariance.topLeftCorner<3, 3>() + measurement_covariance;
      const Eigen::Matrix<double, 6, 3> gain =
          prior_covariance.leftCols<3>() * innovation_covariance.inverse();
      const Eigen::Vector3d innovation = registration.position - prior_position;
      corrected_position = prior_position + gain.topRows<3>() * innovation;
      corrected_velocity = prior_velocity + gain.bottomRows<3>() * innovation;
      Matrix6d update = Matrix6d::Identity();
      update.leftCols<3>() -= gain;
      impl.covariance = update * prior_covariance;
      impl.covariance = 0.5 * (impl.covariance + impl.covariance.transpose());
      // A velocity along the degenerate directions, a Kalman step a
      // direction: what the IMU's integration is held by there.
      const auto holdAxes = [&](const Eigen::Vector3d& velocity,
                                const double variance) {
        for (int axis = 0; axis < 3; ++axis) {
          const Eigen::Vector3d direction = degenerate.col(axis);
          if (direction.isZero()) {
            continue;
          }
          const Eigen::Matrix<double, 6, 1> cross =
              impl.covariance.rightCols<3>() * direction;
          const Eigen::Matrix<double, 6, 1> velocity_gain =
              cross / (direction.dot(cross.tail<3>()) + variance);
          const double velocity_innovation =
              direction.dot(velocity - corrected_velocity);
          corrected_position += velocity_gain.head<3>() * velocity_innovation;
          corrected_velocity += velocity_gain.tail<3>() * velocity_innovation;
          impl.covariance -= velocity_gain * cross.transpose();
        }
      };
      // A source that observes the axis the scans do not gives the body's
      // velocity (specification K129): along a degenerate axis it is taken
      // in the drag's place, whose reading stands 0.2 m/s off at the median.
      const bool source_velocity =
          estimate.degenerate_axes > 0U && impl.has_body_velocity &&
          std::llabs(stamp_ns - impl.body_velocity_stamp_ns) <=
              static_cast<std::int64_t>(impl.config.maximum_axis_velocity_age_s *
                                        1.0e9);
      if (source_velocity) {
        holdAxes(registration.rotation * impl.body_velocity,
                 impl.config.axis_velocity_deviation_mps *
                     impl.config.axis_velocity_deviation_mps);
        axis_held = true;
        estimate.axis_velocity_fused = true;
      }
      // The rotors' drag: the accelerometer's mean reading across the rotor
      // axis over the interval, less its offset, is the body's velocity
      // there. With every axis observed the scans' velocity teaches the
      // offset; a degenerate axis takes the drag's velocity along itself, a
      // Kalman step a direction, which the IMU's integration has nothing
      // else to hold it by.
      Eigen::Vector3d reading = Eigen::Vector3d::Zero();
      if (impl.config.rotor_drag_1ps > 0.0 && !impl.holding && interval_s > 0.0 &&
          impl.meanAccelerometer(stamp_ns, reading)) {
        const Eigen::Quaterniond& rotation = registration.rotation;
        Eigen::Vector3d body_velocity = rotation.conjugate() * corrected_velocity;
        const Eigen::Vector2d across = reading.head<2>() - impl.rotor_drag_offset;
        if (estimate.degenerate_axes == 0U && estimate.gated_axes == 0U) {
          impl.rotor_drag_offset +=
              impl.config.accelerometer_bias_gain *
              (across + impl.config.rotor_drag_1ps * body_velocity.head<2>());
        } else if (!source_velocity && estimate.degenerate_axes > 0U &&
                   across.cwiseAbs().maxCoeff() < kMaximumRotorDragMps2) {
          // The coefficient is not the same at every speed (the camera
          // estimator's ran 11 percent low at 1.8 m/s, specification K21):
          // the deviation grows by itself for each metre a second the axis
          // is carried at. The carried velocity's speed, not the reading's:
          // by its own speed a reading is trusted the more the lower it is,
          // and the readings scatter a metre a second and more scan to scan
          // (r5271, r5274: two readings of 0.3 m/s at 4.5 m/s moved the
          // estimate 0.65 and 1.62 m back, one of 7.4 m/s 0.03 m on).
          const double deviation = impl.config.rotor_drag_velocity_deviation_mps *
                                   (1.0 + body_velocity.head<2>().norm());
          const double variance = deviation * deviation;
          body_velocity.head<2>() = -across / impl.config.rotor_drag_1ps;
          holdAxes(rotation * body_velocity, variance);
          axis_held = true;
        }
      }
      // The outside height: with every axis observed the pose's z teaches
      // its offset; a degenerate axis that climbs (a sloped tunnel, whose
      // scans read the floor and not the place along it) takes the height
      // along itself at the slope's ratio, a Kalman step a direction. The
      // IMU and the drag leave that place to an outside level that itself
      // rests on this estimate's position (r5112: 2.4 degrees off, 84 m).
      if (height_read) {
        if (estimate.degenerate_axes == 0U && estimate.gated_axes == 0U) {
          impl.height_offset_m +=
              impl.config.height_prior_share *
              (corrected_position.z() - height_prior_z - impl.height_offset_m);
        }
        for (int axis = 0; axis < 3; ++axis) {
          const Eigen::Vector3d direction = degenerate.col(axis);
          if (direction.isZero()) {
            continue;
          }
          const double slope = direction.z();
          const Eigen::Matrix<double, 6, 1> cross =
              impl.covariance.leftCols<3>() * direction;
          const Eigen::Matrix<double, 6, 1> height_gain =
              slope * cross /
              (slope * slope * direction.dot(cross.head<3>()) +
               kHeightDeviationM * kHeightDeviationM);
          const double height_innovation =
              height_prior_z + impl.height_offset_m - corrected_position.z();
          corrected_position += height_gain.head<3>() * height_innovation;
          corrected_velocity += height_gain.tail<3>() * height_innovation;
          impl.covariance -= slope * height_gain * cross.transpose();
        }
      }
      keyframe_position =
          corrected_position + observed * (registration.position - corrected_position);
      impl.covariance = 0.5 * (impl.covariance + impl.covariance.transpose());
      const Eigen::Vector3d correction = corrected_position - prior_position;
      const double speed = prior_velocity.norm();
      estimate.correction_along_track_m =
          speed > 0.1 ? correction.dot(prior_velocity) / speed : 0.0;
      corrected_rotation = registration.rotation;
      estimate.position_variance_m2 =
          impl.covariance.topLeftCorner<3, 3>().diagonal().cwiseMax(1.0e-4);
      estimate.velocity_variance_m2ps2 =
          impl.covariance.bottomRightCorner<3, 3>().diagonal().cwiseMax(1.0e-4);
      const Eigen::Matrix3d rotational = registration.information.topLeftCorner<3, 3>();
      const Eigen::Matrix3d orientation_covariance =
          residual_variance *
          (rotational + 1.0e-6 * Eigen::Matrix3d::Identity()).inverse();
      estimate.orientation_variance_rad2 =
          orientation_covariance.diagonal().cwiseMax(1.0e-6).cwiseMin(0.1);
      // A share of the rotation the IMU missed over the interval goes to
      // the gyroscope bias.
      const Eigen::Vector3d attitude_error =
          logRotation(prior_rotation.conjugate() * registration.rotation);
      if (interval_s > 0.0) {
        impl.gyro_bias += impl.config.gyro_bias_gain * attitude_error / interval_s;
        const double bias_norm = impl.gyro_bias.norm();
        if (bias_norm > impl.config.maximum_gyro_bias_radps) {
          impl.gyro_bias *= impl.config.maximum_gyro_bias_radps / bias_norm;
        }
        // The velocity the scans took back along the axes they observed is
        // the acceleration the IMU carried too much over the interval: a
        // share of it goes to the accelerometer's bias, in the body. An axis
        // the scans do not observe teaches nothing and rides the bias the
        // others taught before it.
        if (!impl.holding) {
          impl.accelerometer_bias -=
              impl.config.accelerometer_bias_gain *
              (prior_rotation.conjugate() *
               (observed * (corrected_velocity - prior_velocity))) /
              interval_s;
          const double accelerometer_bias_norm = impl.accelerometer_bias.norm();
          if (accelerometer_bias_norm > impl.config.maximum_accelerometer_bias_mps2) {
            impl.accelerometer_bias *=
                impl.config.maximum_accelerometer_bias_mps2 / accelerometer_bias_norm;
          }
        }
      }
    }
  }
  // The IMU alone carries a degenerate axis only so long (the
  // configuration's word on r3176); the run ends with a scan that observes
  // every axis, or whose degenerate axis took a velocity along itself.
  if (healthy && estimate.degenerate_axes > 0U && !axis_held) {
    if (impl.degenerate_since_ns == 0) {
      impl.degenerate_since_ns = stamp_ns;
    }
    healthy = 1.0e-9 * static_cast<double>(stamp_ns - impl.degenerate_since_ns) <=
              impl.config.maximum_degenerate_dead_reckoning_s;
  } else if (healthy) {
    impl.degenerate_since_ns = 0;
  }
  if (healthy) {
    impl.stamp_ns = stamp_ns;
    impl.position = corrected_position;
    impl.rotation = corrected_rotation;
    impl.velocity = corrected_velocity;
    impl.dropImuUpTo(stamp_ns);
    const bool keyframe_due =
        !impl.has_keyframe ||
        (impl.position - impl.last_keyframe_position).norm() >=
            impl.config.keyframe_translation_m ||
        logRotation(impl.last_keyframe_rotation.conjugate() * impl.rotation).norm() >=
            impl.config.keyframe_rotation_rad;
    if (keyframe_due) {
      Keyframe keyframe;
      keyframe.position = keyframe_position;
      keyframe.rotation = impl.rotation;
      keyframe.points_world.reserve(thinned.size());
      const Eigen::Matrix3d rotation = impl.rotation.toRotationMatrix();
      for (const Eigen::Vector3d& point : thinned) {
        keyframe.points_world.emplace_back(rotation * point + keyframe_position);
      }
      impl.submap.insert(std::move(keyframe));
      impl.last_keyframe_position = impl.position;
      impl.last_keyframe_rotation = impl.rotation;
      impl.has_keyframe = true;
    }
    impl.has_registered = true;
    impl.holding = false;
    impl.registered_stamp_ns = stamp_ns;
    impl.registered_position = impl.position;
    impl.registered_velocity = impl.velocity;
    impl.axis_carried = estimate.degenerate_axes > 0U;
    impl.carried_direction = carried_direction;
  } else if (impl.has_registered) {
    // Hold at the carried pose: the attitude keeps following the gyroscope,
    // the position waits for a scan that registers.
    impl.holding = true;
    impl.stamp_ns = stamp_ns;
    impl.position = prior_position;
    impl.rotation = prior_rotation;
    impl.velocity = impl.registered_velocity;
    impl.dropImuUpTo(stamp_ns);
  }
  estimate.healthy = healthy;
  estimate.position_ned_m = impl.position;
  estimate.body_to_ned = impl.rotation;
  estimate.velocity_ned_mps = impl.velocity;
  estimate.accelerometer_bias_mps2 = impl.accelerometer_bias;
  estimate.submap_points = impl.submap.pointCount();
  estimate.keyframes = impl.submap.keyframeCount();
  return estimate;
}

} // namespace drone_city_nav
