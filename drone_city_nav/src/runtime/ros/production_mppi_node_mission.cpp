#include <memory>

#include "production_mppi_execution_control.hpp"
#include "production_mppi_mission_flow.hpp"
#include "production_mppi_node.hpp"

namespace drone_city_nav {

std::shared_ptr<const ProductionNavigationObjectiveState>
ProductionMppiNode::navigationObjectiveState() const {
  return mission_flow_->objectiveState();
}

std::shared_ptr<const ProductionNavigationObjective>
ProductionMppiNode::navigationObjective() const {
  return mission_flow_->objective();
}

// Whether what a planning tick sampled is still what the node holds, at the
// commit of a goal's capture: the mission flow asks under the input scope.
ProductionMppiMissionCaptureCurrency
ProductionMppiNode::missionCaptureWitnessCurrentLocked(
    const ProductionMppiMissionCaptureWitness& witness) const {
  const ProductionMppiNavigation& navigation = witness.navigation;
  const ProductionMppiVehicleStatus& vehicle_status = witness.vehicle_status;
  const std::shared_ptr<const CommittedExecutionAuthority3D>& execution_authority =
      witness.execution_authority;
  const AppliedControlEvidence3D& applied_control = execution_authority->control();
  const ExecutionOwnerIdentity3D& execution_horizon_owner =
      execution_authority->owner();
  const std::int64_t commit_now_ns = witness.commit_now_ns;
  const std::uint64_t applied_control_discontinuity_generation =
      witness.applied_control_discontinuity_generation;
  const bool applied_control_discontinuity_generation_valid =
      witness.applied_control_discontinuity_generation_valid;
  const bool commit_time_valid =
      commit_now_ns >= witness.tick_now_ns && navigation_.receive_stamp_ns > 0 &&
      commit_now_ns >= navigation_.receive_stamp_ns &&
      static_cast<double>(commit_now_ns - navigation_.receive_stamp_ns) * 1.0e-6 <=
          config_.execution.maximum_pose_age_ms;
  const bool navigation_current =
      navigation_.revision == navigation.revision &&
      navigation_.source_timestamp_us == navigation.source_timestamp_us &&
      navigation_.receive_stamp_ns == navigation.receive_stamp_ns &&
      navigation_.valid == navigation.valid &&
      navigation_.position_velocity_authoritative ==
          navigation.position_velocity_authoritative &&
      !navigation_revision_exhausted_ && !navigation_frame_reset_unresolved_;
  const bool status_current =
      vehicle_status_.revision == vehicle_status.revision &&
      vehicle_status_.source_timestamp_us == vehicle_status.source_timestamp_us &&
      vehicle_status_.receive_stamp_ns == vehicle_status.receive_stamp_ns &&
      vehicle_status_.valid == vehicle_status.valid &&
      vehicle_status_.armed == vehicle_status.armed &&
      !vehicle_status_epoch_probation_ && !vehicle_status_revision_exhausted_ &&
      vehicleStatusAuthoritativeForExecution(
          vehicle_status_, true, commit_now_ns,
          config_.execution.maximum_vehicle_status_age_ms);
  // The offboard's control feedback installs a new authority revision on
  // every message, for the same plan, lease and input. That successor is
  // the same authority for the capture: only a plan or lease change makes
  // the tick's witness stale.
  const std::shared_ptr<const CommittedExecutionAuthority3D> current_authority =
      execution_supervisor_.authority();
  const bool authority_current =
      current_authority == execution_authority ||
      isControlEvidenceOnlyAuthoritySuccessor3D(execution_authority, current_authority);
  const bool owner_current =
      authority_current && execution_horizon_owner.valid &&
      execution_horizon_owner.valid_from_ns > 0 &&
      execution_horizon_owner.valid_until_ns > execution_horizon_owner.valid_from_ns &&
      commit_now_ns >= execution_horizon_owner.valid_from_ns &&
      commit_now_ns < execution_horizon_owner.valid_until_ns;
  const bool feedback_current =
      authority_current && applied_control.valid &&
      !applied_control.control_authoritative &&
      applied_control.execution_mode == ExecutionAuthorityMode3D::kPositionHold &&
      applied_control.source_stamp_ns > 0 &&
      applied_control.receive_stamp_ns >= applied_control.source_stamp_ns &&
      commit_now_ns >= applied_control.source_stamp_ns &&
      commit_now_ns >= applied_control.receive_stamp_ns &&
      static_cast<double>(commit_now_ns - applied_control.source_stamp_ns) * 1.0e-6 <=
          config_.execution.maximum_control_feedback_age_ms &&
      static_cast<double>(commit_now_ns - applied_control.receive_stamp_ns) * 1.0e-6 <=
          config_.execution.maximum_control_feedback_age_ms;
  const bool revocation_current =
      requested_execution_revocation_.load(std::memory_order_acquire) ==
      handled_execution_revocation_request_;
  const bool feedback_continuity_current =
      applied_control_discontinuity_generation_valid &&
      !applied_control_discontinuity_generation_exhausted_ &&
      applied_control_discontinuity_generation_ ==
          applied_control_discontinuity_generation;
  return ProductionMppiMissionCaptureCurrency{
      .commit_time = commit_time_valid,
      .navigation = navigation_current,
      .status = status_current,
      .authority = authority_current,
      .owner = owner_current,
      .feedback = feedback_current,
      .feedback_continuity = feedback_continuity_current,
      .revocation = revocation_current,
  };
}

} // namespace drone_city_nav
