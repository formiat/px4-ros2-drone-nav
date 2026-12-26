#include "production_mppi_world_inputs.hpp"

#include "drone_city_nav/bounded_worker_pool.hpp"
#include "drone_city_nav/producer_epoch_admission.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <utility>

#include "production_mppi_node_types.hpp"

namespace drone_city_nav {

namespace {

[[nodiscard]] ProducerEpochAdmissionConfig
producerEpochConfig(const double maximum_esdf_age_ms,
                    const double stale_esdf_execution_window_ms) noexcept {
  constexpr double kNanosecondsPerMillisecond{1.0e6};
  const double maximum_age_ms = maximum_esdf_age_ms + stale_esdf_execution_window_ms;
  if (!std::isfinite(maximum_age_ms) || maximum_age_ms <= 0.0) {
    return ProducerEpochAdmissionConfig{
        .maximum_observation_age_ns = 0,
        .maximum_confirmation_interval_ns = 0,
    };
  }
  constexpr std::int64_t kMaximumSafeAgeNanoseconds =
      std::numeric_limits<std::int64_t>::max() / 4;
  const double bounded_nanoseconds =
      std::min(maximum_age_ms * kNanosecondsPerMillisecond,
               static_cast<double>(kMaximumSafeAgeNanoseconds));
  const std::int64_t maximum_age_ns = static_cast<std::int64_t>(bounded_nanoseconds);
  return ProducerEpochAdmissionConfig{
      .maximum_observation_age_ns = maximum_age_ns,
      .maximum_confirmation_interval_ns = maximum_age_ns,
  };
}

} // namespace

ProductionMppiWorldInputs::ProductionMppiWorldInputs(
    const ProductionMppiConfig& config, rclcpp::Clock::SharedPtr clock,
    rclcpp::Logger logger, rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr readiness,
    StaticWorldResources3D&& static_world_resources,
    BoundedWorkerPool* const worker_pool, ProductionMppiWorldInputsSources sources)
    : config_{config},
      clock_{std::move(clock)},
      logger_{std::move(logger)},
      world_readiness_pub_{std::move(readiness)},
      sources_{std::move(sources)} {
  const WorldPipeline3D::ProcessingFailureHandler world_failure_handler =
      [this](const std::exception_ptr& failure) {
        try {
          std::rethrow_exception(failure);
        } catch (const std::exception& error) {
          RCLCPP_ERROR(logger_, "WORLD_PIPELINE3D failure: %s", error.what());
        } catch (...) {
          RCLCPP_ERROR(logger_, "WORLD_PIPELINE3D failure: unknown exception");
        }
      };
  if (config_.world.use_static_map) {
    world_pipeline_ = std::make_unique<WorldPipeline3D>(
        StaticWorldRuntime3D{
            .builder_config =
                StaticWorldBuilderConfig3D{
                    .resources = std::move(static_world_resources),
                    .route_lookahead_m = config_.planning.static_esdf_route_lookahead_m,
                    .roi_halo_m = 40.0,
                    .maximum_distance_m =
                        static_cast<double>(
                            config_.control.mppi.risk.preferred_distance_m) +
                        20.0,
                    .worker_pool = worker_pool,
                },
            .request_provider =
                [this](const StaticWorldRefreshRequest3D& refresh) {
                  return makeStaticWorldBuildRequest3D(refresh);
                },
            .commit_context_provider =
                [this]() { return makeStaticWorldCommitContext3D(); },
            .uploader = sources_.upload_esdf,
            .update_handler =
                [this](const StaticWorldUpdate3D& update) {
                  handleStaticWorldUpdate3D(update);
                },
        },
        world_failure_handler);
  } else {
    world_pipeline_ = std::make_unique<WorldPipeline3D>(
        ObservedWorldRuntime3D{
            .builder_config =
                ObservedWorldBuilderConfig3D{
                    .local_window = config_.world.no_static_3d_esdf_window,
                    .footprint = config_.world.physical_footprint,
                    .preferred_distance_m = static_cast<double>(
                        config_.control.mppi.risk.preferred_distance_m),
                    .update_rate_hz = config_.world.no_static_3d_esdf_update_rate_hz,
                    .worker_pool = worker_pool,
                },
            .request_provider =
                [this](std::shared_ptr<const ProductionMppiRawWorld3D> raw_world) {
                  return makeObservedWorldBuildRequest3D(std::move(raw_world));
                },
            .uploader = sources_.upload_esdf,
            .evidence_handler =
                [this](const ObservedWorldEvidenceChange3D& change) {
                  handleObservedWorldEvidenceChange3D(change);
                },
            .update_handler =
                [this](const ObservedWorldUpdate3D& update) {
                  handleObservedWorldUpdate3D(update);
                },
            .now =
                [this]() {
                  return std::chrono::steady_clock::time_point{
                      std::chrono::nanoseconds{clock_->now().nanoseconds()}};
                },
        },
        world_failure_handler);
  }
  raw_world_ingress_ = std::make_unique<RawWorldIngressRos3D>(
      *world_pipeline_, RawWorldIngressRosConfig3D{
                            .producer_epoch = producerEpochConfig(
                                config_.world.maximum_esdf_age_ms,
                                config_.execution.stale_esdf_execution_window_ms),
                            .frame_id = config_.world.frame_id,
                        });
}

void ProductionMppiWorldInputs::onGroundContact(const bool detected) {
  vehicle_land_contact_.store(detected, std::memory_order_release);
  if (detected && !launch_support_confirmed_by_land_detector_.exchange(
                      true, std::memory_order_acq_rel)) {
    RCLCPP_INFO(logger_,
                "LAUNCH_SUPPORT_EVIDENCE source=vehicle_land_detector state=latched");
  }
  vehicle_land_contact_received_.store(true, std::memory_order_release);
}

void ProductionMppiWorldInputs::queueLatestObservedWorldForPose(
    const ProductionMppiNavigation& navigation) {
  if (config_.world.use_static_map || !navigation.world_state_authoritative) {
    return;
  }
  const Point3 position{navigation.state.x, navigation.state.y, navigation.state.z};
  if (!world_pipeline_->observedWorldNeedsRefresh(position)) {
    return;
  }
  static_cast<void>(world_pipeline_->scheduleLatestRawWorldUrgently());
}

void ProductionMppiWorldInputs::requestStaticEsdfWork() {
  if (!config_.world.use_static_map || !sources_.objective()) {
    return;
  }
  {
    const auto lock = sources_.evidence_boundary.input();
    if (!sources_.navigation.valid) {
      return;
    }
  }
  static_cast<void>(world_pipeline_->requestStaticWork());
}

void ProductionMppiWorldInputs::markStaticWorldReady() noexcept {
  world_ready_.store(true, std::memory_order_release);
}

void ProductionMppiWorldInputs::publishWorldReadiness(const bool ready) {
  world_ready_.store(ready, std::memory_order_release);
  std_msgs::msg::Bool message;
  message.data = ready;
  world_readiness_pub_->publish(message);
  RCLCPP_INFO(
      logger_, "PLANNER_WORLD_READY ready=%s source=%s", ready ? "true" : "false",
      config_.world.use_static_map ? "resident_static_esdf" : "raw_snapshot_esdf");
}

} // namespace drone_city_nav
