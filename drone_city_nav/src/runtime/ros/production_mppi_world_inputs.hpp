#pragma once

// The planner node's world inputs (roadmap item 52): the raw world the
// obstacle memory sends, the world pipeline that builds the distance field of
// it or of the static map, the planner's world readiness and the launch
// support's evidence. A class of its own: it reads the node through the
// sources below alone, and the node reads it through the accessors.

#include "drone_city_nav/footprint_geometry_3d.hpp"
#include "drone_city_nav/msg/obstacle_memory_status.hpp"
#include "drone_city_nav/msg/raw_obstacle_delta3_d.hpp"
#include "drone_city_nav/msg/raw_obstacle_snapshot3_d.hpp"
#include "drone_city_nav/route_release_3d.hpp"
#include "drone_city_nav/transport_latency_ros.hpp"
#include "drone_city_nav/world_snapshot_3d.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

#include "execution_evidence_boundary_3d.hpp"
#include "production_mppi_config.hpp"
#include "raw_world_ingress_ros_3d.hpp"
#include "world_pipeline_3d.hpp"

namespace drone_city_nav {

class BoundedWorkerPool;
class CommittedExecutionAuthority3D;
class ExecutionSupervisor3D;
class RouteLifecycleCoordinator3D;
struct ProductionMppiNavigation;
struct ProductionNavigationObjective;

// What the world inputs read of the node and what they ask of it.
struct ProductionMppiWorldInputsSources {
  ExecutionEvidenceBoundary3D& evidence_boundary;
  // Read under the boundary's input scope.
  const ProductionMppiNavigation& navigation;
  const ExecutionSupervisor3D& execution_supervisor;
  // The node makes the coordinator after the world inputs.
  const std::unique_ptr<RouteLifecycleCoordinator3D>& route_lifecycle;
  const std::atomic_bool& vehicle_navigation_ready;
  const std::atomic<std::uint64_t>& observed_route_blocked_raw_revision;
  std::atomic<std::uint64_t>& observed_route_replan_dispatched_raw_revision;
  std::function<std::shared_ptr<const ProductionNavigationObjective>()> objective;
  // Called under the boundary's evidence scope: a raw world that can no
  // longer be trusted revokes the execution.
  std::function<void()> revoke_execution_for_unavailable_world;
  // A raw world committed, by its producer and revision (the frame reset's
  // verdict, specification K77, is the node's).
  std::function<void(std::uint64_t, std::uint64_t)> raw_world_committed;
  std::function<void(RouteReleaseReason3D, std::uint64_t)> request_static_route_replan;
  std::function<bool(const std::shared_ptr<const WorldSnapshot3D>&,
                     const ProductionWorldBuildTelemetry3D&, bool&)>
      request_initial_route_search;
  std::function<WorldEsdfUploadResult3D(const WorldEsdfUploadRequest3D&)> upload_esdf;
};

class ProductionMppiWorldInputs final {
public:
  ProductionMppiWorldInputs(const ProductionMppiConfig& config,
                            rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger,
                            rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr readiness,
                            StaticWorldResources3D&& static_world_resources,
                            BoundedWorkerPool* worker_pool,
                            ProductionMppiWorldInputsSources sources);

  ProductionMppiWorldInputs(const ProductionMppiWorldInputs&) = delete;
  ProductionMppiWorldInputs& operator=(const ProductionMppiWorldInputs&) = delete;
  ProductionMppiWorldInputs(ProductionMppiWorldInputs&&) = delete;
  ProductionMppiWorldInputs& operator=(ProductionMppiWorldInputs&&) = delete;

  void onRawObstacleSnapshot3D(msg::RawObstacleSnapshot3D::ConstSharedPtr message,
                               const rclcpp::MessageInfo& info);
  void onRawObstacleDelta3D(msg::RawObstacleDelta3D::ConstSharedPtr message,
                            const rclcpp::MessageInfo& info);
  void onMemoryStatus(const msg::ObstacleMemoryStatus& message);
  void onGroundContact(bool detected);
  void queueLatestObservedWorldForPose(const ProductionMppiNavigation& navigation);
  void requestStaticEsdfWork();
  void publishWorldReadiness(bool ready);

  [[nodiscard]] WorldPipeline3D& pipeline() noexcept {
    return *world_pipeline_;
  }

  [[nodiscard]] RawWorldIngressRos3D& rawIngress() noexcept {
    return *raw_world_ingress_;
  }

  [[nodiscard]] bool worldReady() const noexcept {
    return world_ready_.load(std::memory_order_acquire);
  }

  // The transport hop of the memory's snapshots and deltas into the node, and
  // the receive stamp of the last one.
  [[nodiscard]] const TransportLatencySamples& rawDeliveryMs() const noexcept {
    return raw_delivery_ms_;
  }

  [[nodiscard]] const std::atomic<std::int64_t>&
  lastRawReceiveStampNs() const noexcept {
    return last_raw_receive_stamp_ns_;
  }

private:
  void queueRawWorld3D(const RawObstacleGridUpdate3D& update, double reconstruction_ms);
  void markStaticWorldReady() noexcept;
  [[nodiscard]] StaticWorldBuildRequest3D
  makeStaticWorldBuildRequest3D(const StaticWorldRefreshRequest3D& refresh);
  [[nodiscard]] StaticWorldCommitContext3D makeStaticWorldCommitContext3D();
  void handleStaticWorldUpdate3D(const StaticWorldUpdate3D& update);
  [[nodiscard]] std::optional<ObservedWorldBuildRequest3D>
  makeObservedWorldBuildRequest3D(
      std::shared_ptr<const ProductionMppiRawWorld3D> raw_world);
  void handleObservedWorldEvidenceChange3D(const ObservedWorldEvidenceChange3D& change);
  void handleObservedWorldUpdate3D(const ObservedWorldUpdate3D& update);
  [[nodiscard]] std::optional<ProprioceptiveFreeSpaceSeed3D>
  prepareObservedExecutionEvidence3D(
      const ProductionMppiRawWorld3D& raw_world,
      const ProductionMppiNavigation& navigation,
      const std::shared_ptr<const CommittedExecutionAuthority3D>& execution_authority);

  const ProductionMppiConfig& config_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr world_readiness_pub_;
  ProductionMppiWorldInputsSources sources_;
  bool launch_support_evaluated_{false};
  std::optional<ProprioceptiveFreeSpaceSeed3D> launch_support_seed_;
  std::optional<LaunchSupportContact3D> launch_support_contact_;
  std::atomic_bool vehicle_land_contact_received_{false};
  std::atomic_bool vehicle_land_contact_{false};
  std::atomic_bool launch_support_confirmed_by_land_detector_{false};
  TransportLatencySamples raw_delivery_ms_;
  std::atomic<std::int64_t> last_raw_receive_stamp_ns_{0};
  std::atomic_bool world_ready_{false};
  std::unique_ptr<WorldPipeline3D> world_pipeline_;
  std::unique_ptr<RawWorldIngressRos3D> raw_world_ingress_;
};

} // namespace drone_city_nav
