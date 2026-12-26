#pragma once

// The planner node's mission waypoint flow (roadmap item 52): the objective
// the node navigates to (the configured waypoints' active one, or what the
// objective channel names), the capture gate that reads a goal reached, the
// waypoint's acknowledgement and the step to the next leg. A class of its
// own: it reads the node through the sources below alone.

#include "drone_city_nav/committed_execution_authority_3d.hpp"
#include "drone_city_nav/mission_waypoint_capture_gate.hpp"
#include "drone_city_nav/mission_waypoint_sequence.hpp"
#include "drone_city_nav/msg/mission_waypoint_acknowledgement.hpp"
#include "drone_city_nav/msg/navigation_objective.hpp"
#include "drone_city_nav/types.hpp"

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>

#include "execution_evidence_boundary_3d.hpp"
#include "production_mppi_config.hpp"

namespace drone_city_nav {

struct ProductionMppiNavigation;
struct ProductionMppiVehicleStatus;
struct ProductionNavigationObjective;
struct ProductionNavigationObjectiveState;

// What a planning tick sampled and offers as the witness of a goal's capture.
struct ProductionMppiMissionCaptureWitness {
  const ProductionMppiNavigation& navigation;
  const ProductionMppiVehicleStatus& vehicle_status;
  const std::shared_ptr<const CommittedExecutionAuthority3D>& execution_authority;
  std::uint64_t applied_control_discontinuity_generation{0U};
  bool applied_control_discontinuity_generation_valid{false};
  std::int64_t tick_now_ns{0};
  std::int64_t commit_now_ns{0};
};

// Whether each part of that witness is still what the node holds at the
// capture's commit.
struct ProductionMppiMissionCaptureCurrency {
  bool commit_time{false};
  bool navigation{false};
  bool status{false};
  bool authority{false};
  bool owner{false};
  bool feedback{false};
  bool feedback_continuity{false};
  bool revocation{false};
};

// What the mission flow reads of the node and what it asks of it.
struct ProductionMppiMissionFlowSources {
  ExecutionEvidenceBoundary3D& evidence_boundary;
  // Called under the boundary's input scope with the objective's replan lock.
  std::function<ProductionMppiMissionCaptureCurrency(
      const ProductionMppiMissionCaptureWitness&)>
      capture_witness_current_locked;
  // Called under the boundary's input scope.
  std::function<void()> invalidate_applied_control_witness_locked;
  // An objective of another lineage: the execution has no horizon for it.
  std::function<void()> revoke_execution_for_objective;
  std::function<void()> retire_goal_hold_for_successor_leg;
  std::function<void()> release_route_for_objective;
  // An objective accepted: the static world, where one is flown, is asked for.
  std::function<void()> request_static_world_work;
};

class ProductionMppiMissionFlow final {
public:
  ProductionMppiMissionFlow(
      const ProductionMppiConfig& config, rclcpp::Clock::SharedPtr clock,
      rclcpp::Logger logger,
      rclcpp::Publisher<msg::MissionWaypointAcknowledgement>::SharedPtr acknowledgement,
      std::uint64_t horizon_producer_instance_id,
      ProductionMppiMissionFlowSources sources);

  ProductionMppiMissionFlow(const ProductionMppiMissionFlow&) = delete;
  ProductionMppiMissionFlow& operator=(const ProductionMppiMissionFlow&) = delete;
  ProductionMppiMissionFlow(ProductionMppiMissionFlow&&) = delete;
  ProductionMppiMissionFlow& operator=(ProductionMppiMissionFlow&&) = delete;

  void onNavigationObjective(const msg::NavigationObjective& message);
  // Opens the capture gate's tick with the stamp the tick's observation
  // carries.
  void beginTick(std::int64_t now_ns);
  [[nodiscard]] MissionWaypointUpdate updateWaypoint(
      const std::shared_ptr<const ProductionNavigationObjectiveState>& objective_state,
      const ProductionMppiNavigation& navigation,
      const ProductionMppiVehicleStatus& vehicle_status,
      const std::shared_ptr<const CommittedExecutionAuthority3D>& execution_authority,
      std::uint64_t applied_control_discontinuity_generation,
      bool applied_control_discontinuity_generation_valid,
      bool vehicle_status_epoch_stable, bool goal_capture_latched, std::int64_t now_ns);

  [[nodiscard]] std::shared_ptr<const ProductionNavigationObjectiveState>
  objectiveState() const;
  [[nodiscard]] std::shared_ptr<const ProductionNavigationObjective> objective() const;

  [[nodiscard]] const Point3& missionGoal() const noexcept {
    return mission_goal_;
  }

  [[nodiscard]] const MissionWaypointSequence* waypointSequence() const noexcept {
    return mission_waypoint_sequence_.get();
  }

private:
  void publishAcknowledgement(const ProductionNavigationObjective& completed_objective,
                              const MissionWaypointUpdate& update,
                              const AppliedControlEvidence3D& applied_control,
                              const ExecutionOwnerIdentity3D& execution_horizon_owner,
                              std::int64_t now_ns);

  const ProductionMppiConfig& config_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
  rclcpp::Publisher<msg::MissionWaypointAcknowledgement>::SharedPtr
      mission_waypoint_acknowledgement_pub_;
  const std::uint64_t horizon_producer_instance_id_;
  ProductionMppiMissionFlowSources sources_;
  Point3 mission_goal_;
  std::unique_ptr<MissionWaypointSequence> mission_waypoint_sequence_;
  std::unique_ptr<MissionWaypointCaptureGate> mission_waypoint_capture_gate_;
  std::uint64_t mission_capture_continuity_breaks_{0U};
  // Owner identity of the goal hold observed by the previous capture update,
  // so feedback for the lease a renewal just superseded still counts.
  std::uint64_t last_capture_hold_id_{0U};
  std::uint64_t last_capture_hold_sequence_{0U};
  const char* mission_capture_last_break_reason_{"none"};
  // Published as one immutable state so every reader observes the objective and
  // the tracking-route requirement produced by the same transition.
  std::atomic<std::shared_ptr<const ProductionNavigationObjectiveState>>
      navigation_objective_state_;
  Point3 objective_replan_anchor_;
  std::int64_t objective_replan_stamp_ns_{0};
  std::uint64_t mission_waypoint_acknowledgement_sequence_{0U};
};

} // namespace drone_city_nav
