#pragma once
// The camera estimator's node class: the members and the short methods; its
// constructor is visual_inertial_odometry_node.cpp's, its depth against the
// estimator's map visual_inertial_odometry_node_map.cpp's (split by theme on
// 2026-11-04, the source size contract).

#include "drone_city_nav/autopilot_state_source.hpp"
#include "drone_city_nav/lidar_acquisition_pose.hpp"
#include "drone_city_nav/px4_autopilot_adapter.hpp"
#include "drone_city_nav/px4_map_frame_transform.hpp"
#include "drone_city_nav/px4_ros_time_mapper.hpp"
#include "drone_city_nav/step_acknowledger.hpp"
#include "drone_city_nav/visual_inertial_odometry.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <deque>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "stereo_calibration_ros.hpp"
#include "stereo_feature_tracker.hpp"
#include "stereo_loop_closure.hpp"
#include "stereo_map_registration.hpp"
#include "visual_inertial_gnss_input.hpp"
#include "visual_inertial_odometry_node_internal.hpp"
#include "windowed_mean.hpp"

namespace drone_city_nav::visual_inertial_odometry_node_internal {

class VisualInertialOdometryNode final : public rclcpp::Node {
public:
  // The parameters, the subscriptions and the estimator
  // (visual_inertial_odometry_node.cpp).
  explicit VisualInertialOdometryNode(const rclcpp::NodeOptions& options);

private:
  struct Pair {
    sensor_msgs::msg::Image::ConstSharedPtr left;
    sensor_msgs::msg::Image::ConstSharedPtr right;
    std::int64_t stamp_ns{0};
  };

  struct GyroSample {
    std::int64_t stamp_ns{0};
    Eigen::Vector3d rate_radps{Eigen::Vector3d::Zero()};
  };

  void onImu(const AutopilotImuSample& sample) {
    const std::scoped_lock lock{odometry_mutex_};
    const LidarPoseSourceStampResult source = resolveLidarPoseSourceStamp(
        time_mapper_, sample.timestamp_us, get_clock()->now().nanoseconds());
    if (!source.resolved()) {
      ++unmapped_imu_samples_;
      return;
    }
    const std::int64_t stamp_ns = source.mapped_ros_stamp_ns;
    const bool hole =
        last_imu_stamp_ns_ > 0 && stamp_ns - last_imu_stamp_ns_ > maximum_unaided_ns_;
    if (last_imu_stamp_ns_ > 0 && stamp_ns > last_imu_stamp_ns_) {
      imu_gap_max_ns_ = std::max(imu_gap_max_ns_, stamp_ns - last_imu_stamp_ns_);
    }
    last_imu_stamp_ns_ = std::max(last_imu_stamp_ns_, stamp_ns);
    if (rest_start_stamp_ns_ == 0) {
      rest_start_stamp_ns_ = stamp_ns;
    }
    if (gnss_input_ != nullptr) {
      if (const std::optional<GnssTrustVerdict> gone =
              gnss_input_->expire(get_clock()->now().nanoseconds())) {
        declareGnssTrust(get_logger(), *mission_event_pub_, *gone, 0.0,
                         gnss_trusted_declared_);
      }
    }
    const Eigen::Vector3d gyro{sample.gyro_radps.x, sample.gyro_radps.y,
                               sample.gyro_radps.z};
    odometry_->addImu(VisualInertialImuSample{
        .stamp_ns = stamp_ns,
        .gyro_radps = gyro,
        .accelerometer_mps2 =
            Eigen::Vector3d{sample.accelerometer_mps2.x, sample.accelerometer_mps2.y,
                            sample.accelerometer_mps2.z}});
    gyro_.push_back(GyroSample{.stamp_ns = stamp_ns, .rate_radps = gyro});
    ++imu_samples_;
    // Specification K28: the stream back after a hole. The frames held
    // through it could only meet a lost filter, a second and a half of them
    // under this lock, which kept the restart waiting (r1306); they are
    // dropped, the next frame tracks without the gyroscope's turn across the
    // hole, and the filter starts again here. Only a hole restarts it: one
    // lost after its dead reckoning stays lost (specification K13).
    if (hole && odometry_->initialized()) {
      std::erase_if(pending_,
                    [stamp_ns](const Pair& pair) { return pair.stamp_ns <= stamp_ns; });
      previous_frame_stamp_ns_ = 0;
      if (aided_) {
        restart_due_ = true;
      } else {
        startAfresh("imu_hole");
      }
    }
    if (restart_due_ && reinitialiseFromAutopilot()) {
      restart_due_ = false;
    }
    // A frame waits for the IMU up to its own stamp, in order: the filter
    // clones the pose where the propagation stands. It waits for the
    // barometer's and the magnetometer's streams past its stamp as well, up
    // to a second of the IMU's beyond it (a stream that stopped holds nothing
    // up), and takes the barometer's height stamped last before it: taken
    // as they arrived, the replayed stack read a frame with another count of
    // samples before it and parted from the flown one by 4 to 6 cm from the
    // first minutes (r2875's replay; roadmap item 27 block 6, item 36). The
    // second, not 50 ms: after a long match the executor serves the queued
    // IMU samples before the queued barometer and magnetometer readings
    // stamped earlier, and at 50 ms the frame went ahead of them (r2890's
    // replay parted from the flight at frame 1769 on the feature counts).
    while (!pending_.empty() && streamsPassed(pending_.front().stamp_ns)) {
      const Pair pair = std::move(pending_.front());
      pending_.pop_front();
      heights_applied_ = 0U;
      while (!pending_heights_.empty() &&
             pending_heights_.front().first <= pair.stamp_ns) {
        last_height_m_ = pending_heights_.front().second;
        odometry_->addBarometricHeight(last_height_m_);
        pending_heights_.pop_front();
        ++heights_applied_;
      }
      onPair(pair);
      takeDepthUpTo(pair.stamp_ns - kDepthBehindNs);
    }
    publishToAutopilot(stamp_ns);
  }

  // The autopilot receives the estimate every 40 ms, carried from the last
  // frame through the IMU: at the pair's 7.5 Hz alone one late frame opens
  // the 200 ms without odometry that end its external-vision fusion, and
  // restarting that fusion reset the height by a metre and more in roadmap
  // item 13 (r389, r393, r398). The stamp is the pose's own moment in the
  // autopilot's synchronised clock, as the lidar-inertial node dates its.
  void publishToAutopilot(const std::int64_t stamp_ns) {
    if (!publish_to_autopilot_ || !odometry_->initialized() ||
        stamp_ns - last_autopilot_stamp_ns_ < kAutopilotOdometryPeriodNs) {
      return;
    }
    VisualInertialEstimate estimate = odometry_->predicted(stamp_ns);
    applyMapFrame(estimate, stamp_ns);
    const std::optional<std::int64_t> px4_local_ns =
        time_mapper_.rosToPx4LocalTimeNs(estimate.stamp_ns);
    if ((!estimate.healthy && !estimate.dead_reckoning && !estimate.in_void) ||
        estimate.stamp_ns != stamp_ns || !px4_local_ns.has_value()) {
      return;
    }
    // The void (roadmap item 31, K46) is declared, as dead reckoning is; the
    // autopilot receives the pose as a sound one (quality 100): the vehicle
    // flies on through an emptiness measured, and the offboard's descent
    // (K19) stays the failed light's.
    if (estimate.in_void != void_declared_) {
      RCLCPP_WARN(get_logger(),
                  "VISUAL_INERTIAL_ODOMETRY_VOID started=%s unaided_s=%.2f",
                  estimate.in_void ? "true" : "false", estimate.unaided_s);
      std_msgs::msg::String event;
      event.data = std::string{"VISUAL_INERTIAL_ODOMETRY_VOID started="} +
                   (estimate.in_void ? "true" : "false");
      mission_event_pub_->publish(event);
      void_declared_ = estimate.in_void;
    }
    // Dead reckoning (the ladder's second rung, roadmap item 17 stage 5) is
    // declared; the filter holds its height through it.
    if (estimate.dead_reckoning) {
      if (!dead_reckoning_declared_) {
        RCLCPP_WARN(get_logger(),
                    "VISUAL_INERTIAL_ODOMETRY_DEAD_RECKONING started=true "
                    "unaided_s=%.2f",
                    estimate.unaided_s);
      }
    } else if (dead_reckoning_declared_) {
      RCLCPP_WARN(get_logger(),
                  "VISUAL_INERTIAL_ODOMETRY_DEAD_RECKONING started=false");
    }
    if (estimate.dead_reckoning != dead_reckoning_declared_) {
      std_msgs::msg::String event;
      event.data = std::string{"VISUAL_INERTIAL_ODOMETRY_DEAD_RECKONING started="} +
                   (estimate.dead_reckoning ? "true" : "false");
      mission_event_pub_->publish(event);
    }
    dead_reckoning_declared_ = estimate.dead_reckoning;
    const std::int64_t synchronised_ns =
        *px4_local_ns - time_mapper_.diagnostics().latest_estimated_offset_ns;
    if (synchronised_ns <= 0) {
      return;
    }
    px4_msgs::msg::VehicleOdometry odometry = px4VisualOdometryFromEstimate(
        estimate, static_cast<std::uint64_t>(synchronised_ns / 1000));
    if (estimate.in_void) {
      odometry.quality = 100;
    }
    odometry_pub_->publish(odometry);
    last_autopilot_stamp_ns_ = stamp_ns;
    // Without the trust the estimate stands on the pair alone, whose scale it
    // holds at the speed the pair's own range admits and not at the open
    // sky's (specification K102): that range goes out with every pose until
    // the trust is held, for a planner whose own sensor admits more.
    if (unaided_range_pub_ != nullptr && gnss_input_ != nullptr &&
        !gnss_input_->trusted()) {
      std_msgs::msg::Float64 range;
      range.data = unaided_range_m_;
      unaided_range_pub_->publish(range);
    }
    ++published_poses_;
    // How old the pose is when it leaves for the autopilot: a host that
    // starves the estimator shows here and nowhere else.
    pose_age_max_ns_ =
        std::max(pose_age_max_ns_, get_clock()->now().nanoseconds() - stamp_ns);
  }

  [[nodiscard]] bool streamsPassed(const std::int64_t stamp_ns) const noexcept {
    constexpr std::int64_t kStreamSlackNs{1'000'000'000};
    if (last_imu_stamp_ns_ < stamp_ns) {
      return false;
    }
    const bool slack = last_imu_stamp_ns_ >= stamp_ns + kStreamSlackNs;
    // The depth a stated time behind the frame as well: the frame thread
    // registers it after the frame (takeDepthUpTo), and a depth frame not yet
    // here would be registered a frame later, from another state of the filter.
    return slack ||
           ((last_barometer_stamp_ns_ == 0 || last_barometer_stamp_ns_ >= stamp_ns) &&
            (last_magnetometer_stamp_ns_ == 0 ||
             last_magnetometer_stamp_ns_ >= stamp_ns) &&
            (last_depth_stamp_ns_ == 0 ||
             last_depth_stamp_ns_ >= stamp_ns - kDepthBehindNs));
  }

  void queueIfPaired() {
    if (left_ == nullptr || right_ == nullptr ||
        left_->header.stamp != right_->header.stamp) {
      return;
    }
    Pair pair{.left = std::move(left_), .right = std::move(right_), .stamp_ns = 0};
    left_.reset();
    right_.reset();
    pair.stamp_ns =
        rclcpp::Time{pair.left->header.stamp}.nanoseconds() + frame_stamp_offset_ns_;
    const auto usable = [this](const sensor_msgs::msg::Image& image) {
      return image.encoding == "mono8" && image.width == image_width_ &&
             image.height == image_height_ &&
             image.data.size() >= static_cast<std::size_t>(image.step) * image.height;
    };
    if (!usable(*pair.left) || !usable(*pair.right)) {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "VISUAL_INERTIAL_ODOMETRY rejected=true reason=image_layout "
          "width=%u height=%u encoding=%s",
          pair.left->width, pair.left->height, pair.left->encoding.c_str());
      return;
    }
    pending_.push_back(std::move(pair));
  }

  // The rotation the gyroscope saw between two frame stamps, as the turn of
  // a direction from the previous left camera frame into the current one.
  [[nodiscard]] Eigen::Matrix3d cameraTurn(const std::int64_t from_ns,
                                           const std::int64_t to_ns,
                                           const Eigen::Vector3d& bias) {
    Eigen::Matrix3d body_turn = Eigen::Matrix3d::Identity();
    std::int64_t previous_ns = from_ns;
    for (const GyroSample& sample : gyro_) {
      if (sample.stamp_ns <= from_ns) {
        continue;
      }
      const std::int64_t until_ns = std::min(sample.stamp_ns, to_ns);
      const Eigen::Vector3d turned =
          (sample.rate_radps - bias) *
          (1.0e-9 * static_cast<double>(until_ns - previous_ns));
      const double angle = turned.norm();
      if (angle > 1.0e-12) {
        body_turn = body_turn * Eigen::AngleAxisd{angle, turned / angle};
      }
      previous_ns = until_ns;
      if (sample.stamp_ns >= to_ns) {
        break;
      }
    }
    while (gyro_.size() > 1U && gyro_[1U].stamp_ns <= to_ns) {
      gyro_.pop_front();
    }
    return camera_to_body_.transpose() * body_turn.transpose() * camera_to_body_;
  }

  // A filter no feature has aided yet stands where the vehicle was declared
  // to stand: the vehicle has not left the ground, for the autopilot has no
  // position to take off on before the filter is aided. Started afresh
  // there, it never carries the drift of its IMU alone, nor starts again on
  // the autopilot's pose, which had nothing to vouch for it: on the dark
  // hall's pad, where the estimator found nothing to track for nine
  // minutes, its height ran to 380 m, a hole in the IMU stream restarted it
  // on the autopilot's pose 16 m off, and the vehicle took off on it and
  // struck a wall (r1466).
  void onGnss(const px4_msgs::msg::SensorGps& message) {
    const AutopilotGnssFix fix = px4SensorGpsToAutopilotGnssFix(message);
    const std::optional<std::int64_t> stamp_ns = time_mapper_.px4LocalToRosTimeNs(
        static_cast<std::int64_t>(fix.timestamp_us) * 1000);
    GnssFixSample sample =
        gnssFixSample(fix, stamp_ns.value_or(get_clock()->now().nanoseconds()));
    sample.arrival_ns = get_clock()->now().nanoseconds();
    const bool initialized = odometry_->initialized();
    std::optional<VisualInertialEstimate> predicted;
    if (initialized) {
      predicted = odometry_->predicted(sample.stamp_ns);
    }
    const GnssInputDecision decision =
        gnss_input_->fix(sample, initialized, predicted ? &*predicted : nullptr);
    if (!decision.reference_ready) {
      return;
    }
    if (decision.fuse) {
      odometry_->addAbsolutePosition(decision.position_ned_m, decision.sigma_m,
                                     decision.unaided_drift_m);
      odometry_->addAbsoluteVelocity(decision.velocity_ned_mps,
                                     decision.speed_sigma_mps);
      ++gnss_fused_;
      unaided_path_m_ = 0.0;
    }
    declareGnssTrust(get_logger(), *mission_event_pub_, decision.verdict,
                     decision.position_residual_m, gnss_trusted_declared_);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "%s",
                         GnssInput::summary(decision, fix, gnss_fused_).c_str());
  }

  // What the tracker handed the filter for a frame, as one number (FNV-1a
  // over the features' ids and image coordinates): the frame record's way of
  // saying whether a flight and its replay updated on the same observations.
  static constexpr std::uint64_t kDigestSeed{14695981039346656037ULL};

  static void mix(std::uint64_t& hash, const void* data,
                  const std::size_t size) noexcept {
    const auto* bytes = static_cast<const unsigned char*>(data);
    for (std::size_t index = 0U; index < size; ++index) {
      hash = (hash ^ bytes[index]) * 1099511628211ULL;
    }
  }

  [[nodiscard]] static std::uint64_t
  digest(const std::vector<StereoFeatureObservation>& observations) noexcept {
    std::uint64_t hash = kDigestSeed;
    for (const StereoFeatureObservation& observation : observations) {
      mix(hash, &observation.id, sizeof(observation.id));
      mix(hash, observation.left.data(), 2U * sizeof(double));
      mix(hash, observation.right.data(), 2U * sizeof(double));
    }
    return hash;
  }

  // The IMU samples the node holds stamped in (from, to], their count and one
  // number over their stamps and rates: the frame record's way of saying
  // whether a flight and its replay had the same samples for a frame (the
  // rest second for the frame the pose is declared at). The middleware
  // delivers the stream at best effort, to the stack and to the bag's
  // recorder apart (r2939: the declared states 3e-8 rad apart).
  struct ImuDigest {
    std::size_t samples{0U};
    std::uint64_t hash{kDigestSeed};
  };

  [[nodiscard]] ImuDigest imuBetween(const std::int64_t from_ns,
                                     const std::int64_t to_ns) const noexcept {
    ImuDigest digest;
    for (const GyroSample& sample : gyro_) {
      if (sample.stamp_ns <= from_ns || sample.stamp_ns > to_ns) {
        continue;
      }
      ++digest.samples;
      mix(digest.hash, &sample.stamp_ns, sizeof(sample.stamp_ns));
      mix(digest.hash, sample.rate_radps.data(), 3U * sizeof(double));
    }
    return digest;
  }

  void startAfresh(const char* reason) {
    loopFilterRestarted();
    odometry_ = std::make_unique<VisualInertialOdometry>(odometry_config_);
    rest_start_stamp_ns_ = 0;
    first_frame_stamp_ns_ = 0;
    previous_frame_stamp_ns_ = 0;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                         "VISUAL_INERTIAL_ODOMETRY_START_AFRESH reason=%s", reason);
  }

  void onPair(const Pair& pair) {
    if (!odometry_->initialized()) {
      if (first_frame_stamp_ns_ == 0) {
        first_frame_stamp_ns_ = pair.stamp_ns;
      }
      const std::int64_t due_ns =
          (first_frame_stamp_ns_ + kDeclarePoseMarginNs + kDeclarePoseGridNs - 1) /
          kDeclarePoseGridNs * kDeclarePoseGridNs;
      if (pair.stamp_ns < due_ns || rest_start_stamp_ns_ == 0 ||
          pair.stamp_ns - rest_start_stamp_ns_ < kRestBeforeInitialPoseNs) {
        return;
      }
      odometry_->initialize(pair.stamp_ns, Eigen::Vector3d::Zero(),
                            initial_heading_ned_rad_);
      initialized_stamp_ns_ = pair.stamp_ns;
    }
    const auto started = std::chrono::steady_clock::now();
    // The tracker reads the buffers only: a header over the message's bytes,
    // not a copy (the relay publishes rows without padding, step == width).
    const auto grey = [](const sensor_msgs::msg::Image& image) {
      return cv::Mat{image.data, false}.reshape(1, static_cast<int>(image.height));
    };
    const ImuDigest imu = imuBetween(previous_frame_stamp_ns_ > 0
                                         ? previous_frame_stamp_ns_
                                         : pair.stamp_ns - kRestBeforeInitialPoseNs,
                                     pair.stamp_ns);
    std::optional<Eigen::Matrix3d> turn;
    if (previous_frame_stamp_ns_ > 0) {
      turn = cameraTurn(previous_frame_stamp_ns_, pair.stamp_ns, gyro_bias_);
    }
    const std::array<cv::Mat, 2> rectified_pair =
        rectifier_->rectify(grey(*pair.left), grey(*pair.right));
    const std::vector<StereoFeatureObservation> observations =
        tracker_->track(rectified_pair[0], rectified_pair[1], turn);
    VisualInertialEstimate estimate = odometry_->addFrame(pair.stamp_ns, observations);
    previous_frame_stamp_ns_ = pair.stamp_ns;
    // The path flown since an absolute position was last fused (K95).
    const Eigen::Vector2d horizontal = estimate.position_ned_m.head<2>();
    if (last_frame_horizontal_m_.has_value()) {
      unaided_path_m_ += (horizontal - *last_frame_horizontal_m_).norm();
    }
    last_frame_horizontal_m_ = horizontal;
    aided_ = aided_ || estimate.healthy;
    // Time for its tracks to grow and aid it (a few frames), and no more.
    constexpr std::int64_t kNeverAidedRestartNs{5'000'000'000};
    if (!aided_ && pair.stamp_ns - initialized_stamp_ns_ > kNeverAidedRestartNs) {
      startAfresh("never_aided");
      return;
    }
    gyro_bias_ = estimate.gyro_bias_radps;
    const double frame_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - started)
                                .count();
    ++frames_;
    if (!estimate.healthy) {
      ++frames_without_estimate_;
    }
    // A keyframe's closure moves the frame's target before this frame follows
    // it; this frame, when a keyframe and none is being read, is read next.
    takeLoopReading();
    startLoopReading(pair.stamp_ns, rectified_pair, estimate.healthy);
    // The pose in the map's frame, as the autopilot receives it.
    applyMapFrame(estimate, pair.stamp_ns);
    if (frame_log_) {
      // The down axis in the body frame: the roll and the pitch of the estimate.
      const Eigen::Vector3d down =
          estimate.body_to_ned.conjugate() * Eigen::Vector3d::UnitZ();
      RCLCPP_INFO(
          get_logger(),
          "VIO_FRAME stamp_s=%.3f imu=%" PRIu64 " imu_used=%zu imu_digest=%016" PRIx64
          " heights=%zu height=%.4f "
          "mag_age_ms=%.1f mag_innovation_deg=%.4f observations=%016" PRIx64
          " imu_lag_ms=%.3f tracked=%zu candidates=%zu untriangulated=%zu used=%zu "
          "gated=%zu clones=%zu residual=%.6f healthy=%d position=(%.4f,%.4f,%.4f) "
          "yaw=%.5f roll=%.5f pitch=%.5f velocity=(%.4f,%.4f,%.4f) "
          "accelerometer_bias=(%.4f,%.4f,%.4f)",
          1.0e-9 * static_cast<double>(pair.stamp_ns),
          imu_samples_ - imu_at_last_frame_, imu.samples, imu.hash, heights_applied_,
          last_height_m_,
          1.0e-6 * static_cast<double>(estimate.magnetic_reading_age_ns),
          180.0 / M_PI * estimate.magnetic_innovation_rad, digest(observations),
          1.0e-6 * static_cast<double>(estimate.imu_lag_ns), estimate.tracked_features,
          estimate.candidate_features, estimate.untriangulated_features,
          estimate.used_features, estimate.gated_features, estimate.clones,
          estimate.residual_rms_sigma, estimate.healthy ? 1 : 0,
          estimate.position_ned_m.x(), estimate.position_ned_m.y(),
          estimate.position_ned_m.z(), mapYaw(estimate), std::atan2(down.y(), down.z()),
          -std::asin(std::clamp(down.x(), -1.0, 1.0)), estimate.velocity_ned_mps.x(),
          estimate.velocity_ned_mps.y(), estimate.velocity_ned_mps.z(),
          estimate.accelerometer_bias_mps2.x(), estimate.accelerometer_bias_mps2.y(),
          estimate.accelerometer_bias_mps2.z());
    }
    imu_at_last_frame_ = imu_samples_;
    publishPose(estimate, pair.left->header.stamp);
    publishBodyVelocity(estimate, pair.left->header.stamp);
    const Point2 map_xy = transform_.localPositionToMap(
        Point2{estimate.position_ned_m.x(), estimate.position_ned_m.y()});
    // The published horizontal sigma carries the drift the filter's own
    // covariance does not (specification K95): a share of the path flown with
    // no absolute position, half of its square to each axis.
    const double drift_m = kUnaidedDriftSigmaShare * unaided_path_m_;
    const double drift_variance_m2 = 0.5 * drift_m * drift_m;
    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "VISUAL_INERTIAL_ODOMETRY healthy=%s void=%s tracked=%zu candidates=%zu "
        "used=%zu "
        "gated=%zu untriangulated=%zu residual_sigma=%.2f "
        "weakest_velocity_sigma_mps=%.3f "
        "clones=%zu speed_mps=%.2f frame_ms=%.1f imu_lag_ms=%.1f imu_gap_max_ms=%.1f "
        "pose_age_max_ms=%.1f "
        "imu_samples=%" PRIu64 " frames=%" PRIu64 " frames_without_estimate=%" PRIu64
        " unmapped_imu=%" PRIu64 " published_poses=%" PRIu64
        " position=(%.2f,%.2f,%.2f) yaw=%.3f velocity_sigma_ned=(%.3f,%.3f,%.3f)"
        " accelerometer_bias=(%.3f,%.3f,%.3f) accelerometer_bias_sigma=(%.3f,%.3f,%.3f)"
        " heading_sigma_deg=%.2f position_sigma_m=(%.2f,%.2f,%.2f)"
        " magnetic_innovation_deg=%.2f magnetic_age_ms=%.1f unaided_path_m=%.1f"
        " drag_readings=%" PRIu64 " fast_drag_readings=%" PRIu64
        " height_priors=%" PRIu64,
        estimate.healthy ? "true" : "false", estimate.in_void ? "true" : "false",
        estimate.tracked_features, estimate.candidate_features, estimate.used_features,
        estimate.gated_features, estimate.untriangulated_features,
        estimate.residual_rms_sigma, estimate.weakest_velocity_sigma_mps,
        estimate.clones, estimate.velocity_ned_mps.norm(), frame_ms,
        1.0e-6 * static_cast<double>(estimate.imu_lag_ns),
        1.0e-6 * static_cast<double>(imu_gap_max_ns_),
        1.0e-6 * static_cast<double>(pose_age_max_ns_), imu_samples_, frames_,
        frames_without_estimate_, unmapped_imu_samples_, published_poses_, map_xy.x,
        map_xy.y, -estimate.position_ned_m.z() + transform_.map_origin.z,
        mapYaw(estimate), std::sqrt(estimate.velocity_variance_m2ps2.x()),
        std::sqrt(estimate.velocity_variance_m2ps2.y()),
        std::sqrt(estimate.velocity_variance_m2ps2.z()),
        estimate.accelerometer_bias_mps2.x(), estimate.accelerometer_bias_mps2.y(),
        estimate.accelerometer_bias_mps2.z(),
        std::sqrt(estimate.accelerometer_bias_variance_m2ps4.x()),
        std::sqrt(estimate.accelerometer_bias_variance_m2ps4.y()),
        std::sqrt(estimate.accelerometer_bias_variance_m2ps4.z()),
        180.0 / M_PI * std::sqrt(estimate.orientation_variance_rad2.z()),
        std::sqrt(estimate.position_variance_m2.x() + drift_variance_m2),
        std::sqrt(estimate.position_variance_m2.y() + drift_variance_m2),
        std::sqrt(estimate.position_variance_m2.z()),
        180.0 / M_PI * estimate.magnetic_innovation_rad,
        1.0e-6 * static_cast<double>(estimate.magnetic_reading_age_ns), unaided_path_m_,
        estimate.drag_readings_fused, estimate.fast_drag_readings_fused,
        estimate.height_priors_fused);
    if (frames_ % 8U == 0U) {
      imu_gap_max_ns_ = 0;
      pose_age_max_ns_ = 0;
    }
  }

  // One depth frame against the estimator's long-lived map
  // (visual_inertial_odometry_node_map.cpp).
  void onDepth(const sensor_msgs::msg::PointCloud2& cloud);
  void takeDepthUpTo(std::int64_t stamp_ns);

  // Loop closure (roadmap item 41, visual_inertial_odometry_node_map.cpp): a
  // keyframe is read beside the frame thread and its reading taken four frames
  // after it, the same frame in a flight and in its replay.
  void startLoopReading(std::int64_t stamp_ns,
                        const std::array<cv::Mat, 2>& rectified_pair, bool healthy);
  void takeLoopReading();
  void finishLoopReading();
  void loopFilterRestarted();

  // Specification K28: a filter lost in a hole of its IMU stream (r720,
  // r723: a host frozen for seconds) stayed lost for the flight and the
  // autopilot landed the vehicle. Now the filter starts again on the
  // autopilot's own pose and velocity, which it carried through the hole on
  // its IMU: its frame stays the autopilot's, so the autopilot sees no reset
  // and the navigation stays open (r1294: a restart 3.4 m off reset the
  // autopilot by 3.7 m and the navigation closed for the flight). It starts
  // on the stream's first sample after the hole, healthy from it: the
  // autopilot holds its position valid for about 4.6 s without the external
  // odometry, and a restart that waited for the depth and for features came
  // 1.6 s after a 4 s hole, when the autopilot's failsafe had already let the
  // vehicle drift blind at 2 m/s into a wall (r1296, r1306). Its moment is
  // the autopilot's attitude's own sample on the IMU's clock, the position
  // carried from its own sample (r1304: started at an IMU sample a second
  // behind the attitude, the filter turned through that second twice).
  // Under the odometry mutex; returns whether the filter started.
  bool reinitialiseFromAutopilot() {
    // Both the position and the attitude this recent (they arrive at 50 Hz
    // and more).
    constexpr std::int64_t kAutopilotStateFreshNs{200'000'000};
    std::optional<AutopilotLocalState> local_state;
    std::optional<AutopilotAttitude> attitude;
    const std::int64_t now_ns = get_clock()->now().nanoseconds();
    {
      const std::scoped_lock lock{autopilot_state_mutex_};
      if (now_ns - autopilot_state_ros_ns_ <= kAutopilotStateFreshNs &&
          now_ns - autopilot_attitude_ros_ns_ <= kAutopilotStateFreshNs) {
        local_state = autopilot_local_state_;
        attitude = autopilot_attitude_;
      }
    }
    // The autopilot's position is taken whatever it calls its validity: it
    // stops vouching for it within a second or two of the external odometry
    // falling silent (r1283: invalid 0.8 s after a 2 s hole) while its
    // inertial dead reckoning is still the best prior there is.
    const auto finite3 = [](const auto& value) {
      return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
    };
    if (!local_state.has_value() || !attitude.has_value() ||
        !finite3(local_state->position) || !finite3(local_state->velocity)) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "VISUAL_INERTIAL_ODOMETRY_REINITIALISATION outcome=no_prior");
      return false;
    }
    const LidarPoseSourceStampResult position_stamp = resolveLidarPoseSourceStamp(
        time_mapper_, local_state->timestamp_sample_us, now_ns);
    const LidarPoseSourceStampResult attitude_stamp = resolveLidarPoseSourceStamp(
        time_mapper_, attitude->timestamp_sample_us, now_ns);
    if (!position_stamp.resolved() || !attitude_stamp.resolved()) {
      return false;
    }
    const std::int64_t restart_ns = attitude_stamp.mapped_ros_stamp_ns;
    // The autopilot's pose in the frame the filter publishes in: its position
    // in the map's frame back to the local NED, its velocity likewise, its
    // attitude's quaternion turning the body into NED (r1288: inverted, the
    // heading came out mirrored).
    const Point2 local_xy = transform_.mapPositionToLocal(
        Point2{local_state->position.x, local_state->position.y});
    const Point2 local_velocity = transform_.mapVectorToLocal(
        Point2{local_state->velocity.x, local_state->velocity.y});
    const Eigen::Vector3d velocity_ned{local_velocity.x, local_velocity.y,
                                       -local_state->velocity.z};
    const Eigen::Vector3d position_ned =
        Eigen::Vector3d{local_xy.x, local_xy.y,
                        -(local_state->position.z - transform_.map_origin.z)} +
        velocity_ned * (1.0e-9 * static_cast<double>(
                                     restart_ns - position_stamp.mapped_ros_stamp_ns));
    const Eigen::Quaterniond rotation_ned =
        Eigen::Quaterniond{attitude->quaternion[0], attitude->quaternion[1],
                           attitude->quaternion[2], attitude->quaternion[3]}
            .normalized();
    // The filter's own frame lies the applied map offset behind the published
    // one.
    const MapFrameOffset applied = map_registration_.applied();
    const Eigen::Matrix3d rotation = applied.rotation();
    loopFilterRestarted();
    odometry_->reinitialize(
        restart_ns, rotation.transpose() * (position_ned - applied.translation),
        rotation.transpose() * velocity_ned,
        Eigen::Quaterniond{rotation.transpose() * rotation_ned.toRotationMatrix()});
    ++reinitialisations_;
    const Eigen::Matrix3d body_to_ned = rotation_ned.toRotationMatrix();
    RCLCPP_WARN(get_logger(),
                "VISUAL_INERTIAL_ODOMETRY_REINITIALISATION outcome=started "
                "position=(%.2f,%.2f,%.2f) heading_deg=%.1f attitude_age_ms=%.0f "
                "reinitialisations=%" PRIu64,
                position_ned.x(), position_ned.y(), position_ned.z(),
                std::atan2(body_to_ned(1, 0), body_to_ned(0, 0)) * 180.0 / M_PI,
                1.0e-6 * static_cast<double>(now_ns - restart_ns), reinitialisations_);
    return true;
  }

  // The estimate in the map's frame, as published (the module's applied offset).
  void applyMapFrame(VisualInertialEstimate& estimate, const std::int64_t stamp_ns) {
    map_registration_.applyFrame(estimate, stamp_ns);
  }

  [[nodiscard]] double mapYaw(const VisualInertialEstimate& estimate) const noexcept {
    const Eigen::Quaterniond& q = estimate.body_to_ned;
    const double heading = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                      1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
    return transform_.px4HeadingToMapYaw(heading);
  }

  // The estimate in the map frame, yaw only in the orientation: what the
  // mission check compares with the true pose. The health rides in the frame
  // name, as the lidar-inertial estimate's does.
  void publishPose(const VisualInertialEstimate& estimate,
                   const builtin_interfaces::msg::Time& stamp) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = estimate.healthy ? "map" : "map_unhealthy";
    const Point2 map_xy = transform_.localPositionToMap(
        Point2{estimate.position_ned_m.x(), estimate.position_ned_m.y()});
    pose.pose.position.x = map_xy.x;
    pose.pose.position.y = map_xy.y;
    pose.pose.position.z = -estimate.position_ned_m.z() + transform_.map_origin.z;
    const double yaw = mapYaw(estimate);
    pose.pose.orientation.w = std::cos(0.5 * yaw);
    pose.pose.orientation.z = std::sin(0.5 * yaw);
    pose_pub_->publish(pose);
  }

  // The body's velocity (forward, right, down) at a frame, for an estimator
  // that asks this one for it (specification K129: the lidar-inertial
  // estimator, along an axis its scans do not observe): published while the
  // estimate is healthy and the pair's tracker holds the frame.
  void publishBodyVelocity(const VisualInertialEstimate& estimate,
                           const builtin_interfaces::msg::Time& stamp) {
    if (!estimate.healthy || estimate.tracked_features < kBodyVelocityMinimumTracked) {
      return;
    }
    const Eigen::Vector3d velocity =
        estimate.body_to_ned.conjugate() * estimate.velocity_ned_mps;
    geometry_msgs::msg::TwistStamped twist;
    twist.header.stamp = stamp;
    twist.header.frame_id = "body_frd";
    twist.twist.linear.x = velocity.x();
    twist.twist.linear.y = velocity.y();
    twist.twist.linear.z = velocity.z();
    body_velocity_pub_->publish(twist);
  }

  // The filter is read and advanced by the IMU and frame thread and by the
  // depth thread.
  std::mutex odometry_mutex_;
  std::unique_ptr<VisualInertialOdometry> odometry_;
  rclcpp::CallbackGroup::SharedPtr depth_group_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr depth_sub_;
  // The long-lived map, its registrations and the offset to the map's frame
  // (roadmap items 19 and 40); `map_registration` "measure" reads without moving.
  StereoMapRegistration map_registration_;
  bool map_registration_act_{true};
  // The keyframes and their graph (roadmap item 41); `loop_closure` "act" by
  // default, "measure" reads the closures without moving the frame, "off"
  // keeps no keyframe. The
  // reading in flight is declared after its owner: it is waited for first.
  std::unique_ptr<StereoLoopClosure> loop_closure_;
  bool loop_closure_act_{false};
  std::future<StereoLoopClosureReport> loop_reading_;
  int loop_reading_frames_{0};
  Eigen::Vector3d left_camera_body_{Eigen::Vector3d::Zero()};
  std::unique_ptr<StereoFeatureTracker> tracker_;
  std::unique_ptr<AutopilotStateSource> autopilot_;
  // The autopilot's own estimate, the prior of an initialisation in flight.
  std::mutex autopilot_state_mutex_;
  std::optional<AutopilotLocalState> autopilot_local_state_;
  std::optional<AutopilotAttitude> autopilot_attitude_;
  std::int64_t autopilot_state_ros_ns_{0};
  std::int64_t autopilot_attitude_ros_ns_{0};
  std::int64_t maximum_unaided_ns_{0};
  bool restart_due_{false};
  // Whether any frame has aided the filter since the node started (onPair).
  bool aided_{false};
  VisualInertialOdometryConfig odometry_config_;
  // The first IMU stamp since the start: the rest is measured from it.
  std::int64_t rest_start_stamp_ns_{0};
  std::int64_t first_frame_stamp_ns_{0};
  std::int64_t initialized_stamp_ns_{0};
  std::unique_ptr<AutopilotStateSource> autopilot_pose_;
  rclcpp::CallbackGroup::SharedPtr autopilot_pose_group_;
  std::uint64_t reinitialisations_{0U};
  // The first try of the restart under way, on the node's clock; zero: none.
  rclcpp::CallbackGroup::SharedPtr group_;
  std::unique_ptr<StepAcknowledger> step_acknowledger_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr left_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr right_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr body_velocity_pub_;
  // The frames whose velocity is given out: the tracker holds this many
  // features or more (175 to 194 in a tunnel under the vehicle's light).
  static constexpr std::size_t kBodyVelocityMinimumTracked{20U};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mission_event_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_pub_;
  // K102: the range the planner is bounded by while the signal is not trusted;
  // no publisher where the launch names no topic.
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr unaided_range_pub_;
  double unaided_range_m_{0.0};
  bool publish_to_autopilot_{false};
  std::int64_t last_autopilot_stamp_ns_{0};
  bool dead_reckoning_declared_{false};
  // Air at 1.225 kg/m^3 under 9.807 m/s^2: 12.0 Pa a metre near the ground.
  static constexpr double kPressurePerMetrePa{12.013};
  // A second of the barometer's 50 Hz: the lag (24 readings) and the noise
  // (a seventh) of the exponential smoothing at 0.04 it replaced.
  static constexpr std::size_t kPressureWindow{50U};
  WindowedMean pressure_window_{kPressureWindow};
  rclcpp::Subscription<sensor_msgs::msg::FluidPressure>::SharedPtr barometer_sub_;
  rclcpp::Subscription<sensor_msgs::msg::MagneticField>::SharedPtr magnetometer_sub_;
  std::int64_t magnetometer_logged_ns_{0};
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr void_range_sub_;
  bool void_declared_{false};
  rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr gnss_sub_;
  std::unique_ptr<GnssInput> gnss_input_;
  bool gnss_trusted_declared_{false};
  std::uint64_t gnss_fused_{0U};
  // The estimate's horizontal error against the truth is 0.34 percent of the
  // path at the median and 0.82 at the 95th percentile over the open sky with
  // no satellite signal (1184 samples of six flights of 1.6 km), 0.14 and
  // 0.42 in Urban, while the filter's own sigma is 0.03 percent of the path
  // (0.44 m after 1.6 km): one sigma is half a percent of the path flown
  // since an absolute position was fused (tools/drift_share.py; K95).
  static constexpr double kUnaidedDriftSigmaShare{0.005};
  double unaided_path_m_{0.0};
  std::optional<Eigen::Vector2d> last_frame_horizontal_m_;
  std::uint64_t published_poses_{0U};
  sensor_msgs::msg::Image::ConstSharedPtr left_;
  sensor_msgs::msg::Image::ConstSharedPtr right_;
  std::deque<Pair> pending_;

  // The depth frames held for the frame thread (takeDepthUpTo), registered
  // three frame periods behind the frame: the depth node's match lags its
  // frame by 0.15 s at the median and 0.23 at the 95th percentile (K53), so
  // the depth of the third frame back is here before the frame is.
  struct DepthFrame {
    std::int64_t stamp_ns{0};
    std::vector<Eigen::Vector3d> points_body;
  };

  static constexpr std::int64_t kDepthBehindNs{400'000'000};
  static constexpr std::size_t kPendingDepthFrames{32U};
  std::deque<DepthFrame> pending_depth_;
  std::int64_t last_depth_stamp_ns_{0};
  std::deque<GyroSample> gyro_;
  Px4MapFrameTransform transform_;
  Px4RosTimeMapper time_mapper_;
  // The rectified left camera's optical frame in the body (the features'),
  // and the physical one's (the depth's).
  Eigen::Matrix3d camera_to_body_{Eigen::Matrix3d::Identity()};
  Eigen::Matrix3d left_camera_to_body_{Eigen::Matrix3d::Identity()};
  std::unique_ptr<StereoRectifier> rectifier_;
  Eigen::Vector3d gyro_bias_{Eigen::Vector3d::Zero()};
  std::size_t image_width_{0U};
  std::size_t image_height_{0U};
  double initial_heading_ned_rad_{0.0};
  std::int64_t frame_stamp_offset_ns_{0};
  std::int64_t previous_frame_stamp_ns_{0};
  std::int64_t last_imu_stamp_ns_{0};
  std::int64_t last_barometer_stamp_ns_{0};
  std::int64_t last_magnetometer_stamp_ns_{0};
  // The barometer's heights with their stamps, each fed to the filter before
  // the first frame stamped after it.
  std::deque<std::pair<std::int64_t, double>> pending_heights_;
  // The longest interval between consecutive IMU samples over the last eight
  // frames: past 50 ms the filter treats it as a hole.
  std::int64_t imu_gap_max_ns_{0};
  std::int64_t pose_age_max_ns_{0};
  std::uint64_t imu_samples_{0U};
  std::uint64_t unmapped_imu_samples_{0U};
  std::uint64_t frames_{0U};
  std::uint64_t frames_without_estimate_{0U};
  bool frame_log_{false};
  std::uint64_t imu_at_last_frame_{0U};
  std::size_t heights_applied_{0U};
  double last_height_m_{std::numeric_limits<double>::quiet_NaN()};
};

} // namespace drone_city_nav::visual_inertial_odometry_node_internal
