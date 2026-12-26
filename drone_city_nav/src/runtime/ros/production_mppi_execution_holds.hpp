#pragma once

// The planner node's holds and their leases (roadmap item 52): what the
// vehicle is given when no route-directed horizon can be published (the
// retained path, the stop, the hold at rest, the resident owner left to its
// lease, the revocation), the goal's hold, and the revocations the inputs ask
// for. A class of its own: it reads the node through the sources below alone.

#include "drone_city_nav/execution_evidence_3d.hpp"
#include "drone_city_nav/execution_hold_3d.hpp"
#include "drone_city_nav/execution_horizon_commit_3d.hpp"
#include "drone_city_nav/execution_supervisor_3d.hpp"
#include "drone_city_nav/local_hold_pin.hpp"
#include "drone_city_nav/msg/mppi_trajectory_horizon.hpp"
#include "drone_city_nav/offboard_session_admission.hpp"
#include "drone_city_nav/types.hpp"

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string_view>

#include "execution_evidence_boundary_3d.hpp"
#include "production_mppi_config.hpp"
#include "production_mppi_execution_control.hpp"
#include "raw_world_ingress_ros_3d.hpp"

namespace drone_city_nav {

struct ProductionMppiExecutionCycle;
enum class ProductionMppiHorizonCommitStatus : std::uint8_t;

// What the holds read of the node and what they ask of it.
struct ProductionMppiExecutionHoldsSources {
  ExecutionEvidenceBoundary3D& evidence_boundary;
  ExecutionSupervisor3D& execution_supervisor;
  // The node makes the publisher after the holds.
  const rclcpp::Publisher<msg::MppiTrajectoryHorizon>::SharedPtr& execution_horizon_pub;
  // The sequence of the horizons on the wire, the publication's and the
  // revocations' alike.
  std::uint64_t& execution_horizon_sequence;
  const std::atomic<std::shared_ptr<const VersionedLatestSensorEvidence3D>>&
      latest_sensor_evidence;
  const std::atomic_bool& latest_sensor_evidence_identity_conflicted;
  // Read under the boundary's input scope.
  const OffboardSessionAdmissionState& offboard_session_admission;
  const std::int64_t& offboard_session_receive_stamp_ns;
  const bool& navigation_frame_reset_unresolved;
  const std::int64_t& last_planning_tick_period_ns;
  std::function<RawWorldIngressSnapshot3D()> raw_world_snapshot;
  std::function<msg::MppiTrajectoryHorizon(const ProductionMppiExecutionCycle&,
                                           std::int64_t, ProductionMppiExecutionMode,
                                           ProductionMppiExecutionReason)>
      make_execution_horizon;
  std::function<ProductionMppiHorizonCommitStatus(const ProductionMppiExecutionCycle&,
                                                  const msg::MppiTrajectoryHorizon&,
                                                  ExecutionHorizonLeaseCandidate3D)>
      commit_and_publish;
  std::function<std::optional<ProductionMppiExecutionPublication>(
      const ProductionMppiExecutionCycle&, ProductionMppiExecutionReason, bool*, bool*)>
      retain_active_finite_path;
  std::function<ProductionMppiExecutionPublication(
      const ProductionMppiExecutionCycle&, ProductionMppiExecutionReason, bool*)>
      publish_stop_execution;
  std::function<void(std::uint64_t,
                     const std::shared_ptr<const VersionedObservedRawWorld3D>&,
                     std::string_view, ProductionMppiPhysicalTrajectoryAuthority)>
      handle_physical_trajectory_collision;
  // Called under the boundary's evidence and input scopes.
  std::function<void()> record_applied_control_discontinuity_locked;
};

class ProductionMppiExecutionHolds final {
public:
  ProductionMppiExecutionHolds(const ProductionMppiConfig& config,
                               rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger,
                               std::uint64_t horizon_producer_instance_id,
                               ProductionMppiExecutionHoldsSources sources);

  ProductionMppiExecutionHolds(const ProductionMppiExecutionHolds&) = delete;
  ProductionMppiExecutionHolds& operator=(const ProductionMppiExecutionHolds&) = delete;
  ProductionMppiExecutionHolds(ProductionMppiExecutionHolds&&) = delete;
  ProductionMppiExecutionHolds& operator=(ProductionMppiExecutionHolds&&) = delete;

  // physical_candidate_rejection: the replacement candidate was rejected by
  // raw or lidar collision evidence ahead of the vehicle. A resident owner is
  // never continued past physical evidence; the execution is revoked so the
  // offboard holds immediately.
  [[nodiscard]] ProductionMppiExecutionPublication
  publishNoExecutablePathHold(const ProductionMppiExecutionCycle& cycle,
                              ProductionMppiExecutionReason reason,
                              bool physical_candidate_rejection = false);
  [[nodiscard]] ProductionMppiExecutionPublication
  publishExplicitHold(const ProductionMppiExecutionCycle& cycle,
                      const Point3& hold_position,
                      ProductionMppiExecutionReason reason);
  [[nodiscard]] ProductionMppiExecutionPublication residentOwnerContinuation(
      ProductionMppiExecutionReason replacement_failure_reason, std::int64_t now_ns,
      const ProductionMppiExecutionPublication& unpublished_revocation,
      bool retire_route_on_expiry);
  // Revokes the resident goal hold once its waypoint is acknowledged, so the
  // successor leg activates from an empty execution base.
  void retireGoalHoldForSuccessorLeg();
  [[nodiscard]] bool handleRequestedExecutionRevocation(std::int64_t now_ns);
  void publishFailClosedExecutionRevocation(ProductionMppiExecutionReason reason,
                                            std::int64_t now_ns);
  // When the optional nonphysical revocation policy is enabled, input callbacks
  // only enqueue a monotonic request. The planning thread owns the snapshot CAS
  // and ROS publication so epoch-reset handling cannot race a normal owner
  // commit. With the default policy, these advisory requests are ignored.
  void requestExecutionRevocation(ProductionMppiExecutionReason reason) noexcept;

  // Whether every revocation the inputs asked for has been handled.
  [[nodiscard]] bool requestedRevocationsHandled() const noexcept {
    return requested_execution_revocation_.load(std::memory_order_acquire) ==
           handled_execution_revocation_request_;
  }

private:
  [[nodiscard]] ProductionMppiExecutionPublication
  publishPositionHold(const ProductionMppiExecutionCycle& cycle,
                      const Point3& hold_position, ProductionMppiExecutionReason reason,
                      ExecutionHoldIntent3D intent);
  // A vehicle at rest whose path has lost its claim on it, when no stop can be
  // flown and no revocation committed: an explicit stationary hold at the rest
  // position, so the offboard does not carry on along the last horizon it
  // accepted. Unpublished when the vehicle still moves.
  [[nodiscard]] ProductionMppiExecutionPublication
  publishRestHold(const ProductionMppiExecutionCycle& cycle,
                  ProductionMppiExecutionReason reason);
  [[nodiscard]] ProductionMppiExecutionPublication
  publishExecutionRevocation(ProductionMppiExecutionReason reason, std::int64_t now_ns,
                             bool physical_route_invalidation = false);
  // Retires an owner whose lease has expired without a replacement: the
  // offboard is already in its local terminal hold, so the plan moves to the
  // revoked state that a stationary capture rearm or a fresh activation takes
  // over. Nothing is published; the wire has no authority to revoke.
  // retire_route: the route itself is finished (the mission goal capture is
  // latched), so the plan is revoked outright instead of suspended.
  void expireResidentOwner(std::int64_t now_ns, bool retire_route);
  // True when the resident hold lease ends within two planning ticks (nominal
  // or measured), the point at which it must be re-leased to keep authority.
  [[nodiscard]] bool residentHoldLeaseNearExpiry(std::int64_t now_ns) const;

  const ProductionMppiConfig& config_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
  const std::uint64_t horizon_producer_instance_id_;
  ProductionMppiExecutionHoldsSources sources_;
  // Where the vehicle last came to rest for a rest hold, kept while it still
  // stands within the hold tolerance of it; see publishRestHold.
  LocalHoldPin rest_hold_anchor_;
  std::atomic<std::uint64_t> requested_execution_revocation_{0U};
  std::uint64_t handled_execution_revocation_request_{0U};
  // A running count the throttled line carries, so that a series of
  // revocations of a moving vehicle is read whole from the lines printed.
  std::uint64_t moving_revocations_{0U};
  std::atomic<std::uint64_t> resident_owner_continuation_ticks_{0U};
};

} // namespace drone_city_nav
