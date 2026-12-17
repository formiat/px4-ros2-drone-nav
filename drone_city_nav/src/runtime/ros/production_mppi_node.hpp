#pragma once

#include "drone_city_nav/applied_control_admission.hpp"
#include "drone_city_nav/autopilot_state.hpp"
#include "drone_city_nav/autopilot_state_source.hpp"
#include "drone_city_nav/bounded_worker_pool.hpp"
#include "drone_city_nav/compiled_trajectory_3d.hpp"
#include "drone_city_nav/cooperative_mppi_adapter.hpp"
#include "drone_city_nav/cooperative_passage_execution.hpp"
#include "drone_city_nav/cooperative_passage_route.hpp"
#include "drone_city_nav/execution_evidence_3d.hpp"
#include "drone_city_nav/execution_supervisor_3d.hpp"
#include "drone_city_nav/flight_envelope.hpp"
#include "drone_city_nav/horizon_renewal_promise.hpp"
#include "drone_city_nav/local_hold_pin.hpp"
#include "drone_city_nav/mission_goal_capture.hpp"
#include "drone_city_nav/mission_waypoint_capture_gate.hpp"
#include "drone_city_nav/mission_waypoint_sequence.hpp"
#include "drone_city_nav/moving_body_tracker_3d.hpp"
#include "drone_city_nav/mppi/finite_execution_path.hpp"
#include "drone_city_nav/mppi/mppi_engine.hpp"
#include "drone_city_nav/mppi_liveness.hpp"
#include "drone_city_nav/mppi_rollout_budget.hpp"
#include "drone_city_nav/mppi_speed_policy.hpp"
#include "drone_city_nav/msg/cooperative_maneuver_command.hpp"
#include "drone_city_nav/msg/cooperative_passage_intent.hpp"
#include "drone_city_nav/msg/latest_sensor_obstacle_scan.hpp"
#include "drone_city_nav/msg/mission_waypoint_acknowledgement.hpp"
#include "drone_city_nav/msg/moving_body_evidence3_d.hpp"
#include "drone_city_nav/msg/mppi_control_feedback.hpp"
#include "drone_city_nav/msg/mppi_trajectory_horizon.hpp"
#include "drone_city_nav/msg/navigation_health.hpp"
#include "drone_city_nav/msg/navigation_objective.hpp"
#include "drone_city_nav/msg/navigation_progress.hpp"
#include "drone_city_nav/msg/obstacle_memory_status.hpp"
#include "drone_city_nav/msg/raw_obstacle_delta3_d.hpp"
#include "drone_city_nav/msg/raw_obstacle_snapshot3_d.hpp"
#include "drone_city_nav/navigation_angular_derivative.hpp"
#include "drone_city_nav/navigation_health_supervisor.hpp"
#include "drone_city_nav/navigation_state_prediction.hpp"
#include "drone_city_nav/observed_esdf_3d.hpp"
#include "drone_city_nav/occupancy_grid.hpp"
#include "drone_city_nav/offboard_session_admission.hpp"
#include "drone_city_nav/passage_volume.hpp"
#include "drone_city_nav/persistent_dstar_lite_planner_3d.hpp"
#include "drone_city_nav/px4_map_frame_transform.hpp"
#include "drone_city_nav/route_3d.hpp"
#include "drone_city_nav/route_lifecycle_3d.hpp"
#include "drone_city_nav/route_planning_3d.hpp"
#include "drone_city_nav/route_progress_3d.hpp"
#include "drone_city_nav/route_successor_improvement_3d.hpp"
#include "drone_city_nav/static_route_extension.hpp"
#include "drone_city_nav/static_route_geometry.hpp"
#include "drone_city_nav/step_acknowledger.hpp"
#include "drone_city_nav/swept_footprint.hpp"
#include "drone_city_nav/tracking_error_tube_3d.hpp"
#include "drone_city_nav/transport_latency_ros.hpp"
#include "drone_city_nav/types.hpp"
#include "drone_city_nav/world_generation.hpp"
#include "drone_city_nav/world_snapshot_3d.hpp"

#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "execution_evidence_boundary_3d.hpp"
#include "production_mppi_config.hpp"
#include "production_mppi_execution_control.hpp"
#include "production_mppi_node_execution_types.hpp"
#include "production_mppi_node_types.hpp"
#include "production_mppi_raw_world.hpp"
#include "production_planner_search_transaction_3d.hpp"
#include "production_route_pipeline_artifacts_3d.hpp"
#include "route_lifecycle_coordinator_3d.hpp"

namespace drone_city_nav {

struct ProductionMppiPlanningTickFinalization;
struct ProductionMppiControllerTick;
struct ProductionMppiExecutionInputPreparation;
struct MppiControllerResult3D;
struct ProductionMppiDiagnosticsSnapshot;
class MppiController3D;
class PlanningCycleCoordinator3D;
struct PlanningCycleOutcome3D;
class ExecutionHorizonAssembler3D;
struct HorizonCandidate3D;
struct ProductionMppiExecutionCycle;
struct ObservedWorldBuildRequest3D;
struct ObservedWorldEvidenceChange3D;
struct ObservedWorldUpdate3D;
struct StaticWorldBuildRequest3D;
struct StaticWorldCommitContext3D;
struct StaticWorldRefreshRequest3D;
struct StaticWorldResources3D;
struct StaticWorldUpdate3D;
enum class ProductionMppiHorizonCommitStatus : std::uint8_t;
class NavigationDiagnosticsSink;
class WorldPipeline3D;
class RawWorldIngressRos3D;
struct RawObstacleGridUpdate3D;

[[nodiscard]] const char*
productionPlanningSearchKindName(ProductionPlanningSearchKind kind) noexcept;

struct DiagnosticsTickView;
struct NavigationDiagnosticsFileRecordDecision;

class ProductionMppiNode final : public rclcpp::Node {
public:
  explicit ProductionMppiNode(const rclcpp::NodeOptions& options);
  ~ProductionMppiNode() override;

  ProductionMppiNode(const ProductionMppiNode&) = delete;
  ProductionMppiNode& operator=(const ProductionMppiNode&) = delete;
  ProductionMppiNode(ProductionMppiNode&&) = delete;
  ProductionMppiNode& operator=(ProductionMppiNode&&) = delete;

private:
  void onLocalState(const AutopilotLocalState& message);
  void onAutopilotStatus(const AutopilotStatus& message);
  void onGroundContact(const AutopilotGroundContact& message);
  void onNavigationReadiness(const std_msgs::msg::Bool& message);
  void onRawObstacleSnapshot3D(msg::RawObstacleSnapshot3D::ConstSharedPtr message,
                               const rclcpp::MessageInfo& info);
  void onRawObstacleDelta3D(msg::RawObstacleDelta3D::ConstSharedPtr message,
                            const rclcpp::MessageInfo& info);
  void onLatestSensorObstacleScan(const msg::LatestSensorObstacleScan& message,
                                  const rclcpp::MessageInfo& info);
  void queueRawWorld3D(const RawObstacleGridUpdate3D& update, double reconstruction_ms);
  void onMovingBodyEvidence(const msg::MovingBodyEvidence3D& message);
  void onMemoryStatus(const msg::ObstacleMemoryStatus& message);
  void onAppliedControl(const msg::MppiControlFeedback& message);
  void recordAppliedControlDiscontinuityLocked() noexcept;
  void invalidateAppliedControlWitnessLocked() noexcept;
  void onNavigationObjective(const msg::NavigationObjective& message);
  void onCooperativeManeuverCommand(const msg::CooperativeManeuverCommand& message);
  void requestStaticEsdfWork();
  void markStaticWorldReady() noexcept;
  void publishWorldReadiness(bool ready);
  [[nodiscard]] NavigationHealthAssessment updateNavigationHealth(
      const std::shared_ptr<const ProductionNavigationObjective>& objective,
      const std::shared_ptr<const CommittedExecutionAuthority3D>& execution_authority,
      bool world_current, std::int64_t now_ns);
  void publishNavigationHealth(const NavigationHealthAssessment& assessment);
  void publishNavigationProgress(const MppiSpeedPolicyResult& speed_policy,
                                 double route_remaining_m, std::int64_t now_ns);
  [[nodiscard]] std::shared_ptr<const ProductionNavigationObjectiveState>
  navigationObjectiveState() const;
  [[nodiscard]] std::shared_ptr<const ProductionNavigationObjective>
  navigationObjective() const;
  void requestRouteRelease(RouteReleaseReason3D reason,
                           std::uint64_t route_generation = 0U);
  void handlePhysicalTrajectoryCollision(
      std::uint64_t route_generation,
      const std::shared_ptr<const VersionedObservedRawWorld3D>& observed_raw_world,
      std::string_view source, ProductionMppiPhysicalTrajectoryAuthority authority);
  void requestStaticRouteReplan(RouteReleaseReason3D reason,
                                std::uint64_t route_generation);
  [[nodiscard]] bool
  requestInitialRouteSearch3D(const std::shared_ptr<const WorldSnapshot3D>& world,
                              const ProductionWorldBuildTelemetry3D& world_telemetry,
                              bool& replaced_pending);
  void maybeRequestStaticRouteExtensionFromExecution(
      const std::shared_ptr<const WorldSnapshot3D>& world,
      const ProductionWorldBuildTelemetry3D& world_build,
      const ProductionRouteExecutionSelection3D& route_execution,
      const ProductionMppiNavigation& navigation, std::int64_t now_ns);
  void maybeRequestStaticRouteExtension(
      const std::shared_ptr<const WorldSnapshot3D>& world,
      const ProductionWorldBuildTelemetry3D& world_build,
      const std::shared_ptr<const CertifiedRouteSuffix3D>& active_route,
      const ProductionMppiNavigation& navigation,
      const RouteProgressProjection3D& route_projection, std::int64_t now_ns);
  void maybeRequestStaticTrackingWorldRefresh(
      const std::shared_ptr<const WorldSnapshot3D>& world,
      const ProductionMppiNavigation& navigation,
      const std::shared_ptr<const ProductionNavigationObjective>& objective,
      std::int64_t now_ns);
  void logRouteLifecycleReplanOutcome3D(const RouteLifecycleReplanOutcome3D& outcome);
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
  void queueLatestObservedWorldForPose(const ProductionMppiNavigation& navigation);
  void processRouteSearch3D(RouteLifecycleUpdate3D update);
  void handleRoutePlanningRejection3D(const RoutePlanningRejection3D& rejection);
  [[nodiscard]] RouteSegmentCompletionAssessment3D
  assessActiveRouteCompletion3D(const Point3& position);
  [[nodiscard]] ProductionRouteActivationSnapshot3D captureRouteActivationSnapshot3D();
  void startPlanningTimer();
  void initializeRuntimeInterfaces(StaticWorldResources3D&& static_world_resources);
  void createCooperativeTrafficInterfaces(
      const rclcpp::SubscriptionOptions& subscription_options);
  [[nodiscard]] MissionWaypointUpdate updateMissionWaypoint(
      const std::shared_ptr<const ProductionNavigationObjectiveState>& objective_state,
      const ProductionMppiNavigation& navigation,
      const ProductionMppiVehicleStatus& vehicle_status,
      const std::shared_ptr<const CommittedExecutionAuthority3D>& execution_authority,
      std::uint64_t applied_control_discontinuity_generation,
      bool applied_control_discontinuity_generation_valid,
      bool vehicle_status_epoch_stable, bool goal_capture_latched, std::int64_t now_ns);
  void publishMissionWaypointAcknowledgement(
      const ProductionNavigationObjective& completed_objective,
      const MissionWaypointUpdate& update,
      const AppliedControlEvidence3D& applied_control,
      const ExecutionOwnerIdentity3D& execution_horizon_owner, std::int64_t now_ns);
  void planningTick();
  void reportPassageEvidence(const PlanningCycleOutcome3D& planning);
  void reportCaptureRearmIneligible(const char* failure);
  void applyRouteExecutionEffects(const PlanningCycleOutcome3D& planning);
  [[nodiscard]] bool proceedPastSupersession(
      ProductionMppiHorizonSupersessionDecision supersession,
      const char* owner_witness_failure,
      const ExecutionOwnerIdentity3D& execution_horizon_owner,
      const ProductionMppiHorizonAcknowledgement& horizon_acknowledgement,
      std::int64_t now_ns);
  // The newest navigation sample and the execution input prepared from it,
  // for a tick whose preparation outlasted half the input's age limit (K124);
  // none when no newer sample or no input is to be had.
  [[nodiscard]] std::optional<
      std::pair<ProductionMppiNavigation, ProductionMppiExecutionInputPreparation>>
  recaptureExecutionInput(const VersionedExecutionInput3D& captured,
                          std::int64_t prepared_ns, std::int64_t tick_now_ns);
  // Reports a sealed successor the plan cannot take, and why.
  void
  reportUnadoptedPendingRoute(const ProductionRouteExecutionSelection3D& execution);
  [[nodiscard]] bool worldGenerationAvailableForPlanning(const WorldSnapshot3D& world,
                                                         std::int64_t now_ns);
  void finalizePlanningTick(const ProductionMppiPlanningTickFinalization& finalization);
  [[nodiscard]] std::optional<MppiControllerResult3D>
  runPlanningController(ProductionMppiControllerTick tick);
  void processDiagnostics(const ProductionMppiDiagnosticsSnapshot& snapshot);
  void writeDiagnosticsFileRecord(
      const DiagnosticsTickView& view,
      const NavigationDiagnosticsFileRecordDecision& file_record);
  void logDiagnosticsEvents(const ProductionMppiDiagnosticsSnapshot& snapshot,
                            const ConstrainedRouteObservation& route_constraint);
  void publishRviz(const ProductionMppiDiagnosticsSnapshot& snapshot);
  void publishSummary();
  [[nodiscard]] ProductionMppiExecutionPublication publishExecutionHorizon(
      const mppi::MppiTickInput& input, const mppi::MppiTickResult& result,
      const WorldSnapshot3D& world,
      const ProductionRouteExecutionSelection3D& route_execution,
      const std::shared_ptr<const ProductionNavigationObjective>& objective,
      const std::shared_ptr<const VersionedExecutionInput3D>& execution_input,
      const std::shared_ptr<const VersionedLatestSensorEvidence3D>&
          latest_sensor_evidence,
      const OffboardSessionAdmissionState& offboard_session,
      std::int64_t offboard_session_receive_stamp_ns,
      ProductionMppiPlanningState planning_state, std::int64_t now_ns);
  [[nodiscard]] ProductionMppiExecutionPublication
  publishPreparedExecutionCycle(const ProductionMppiExecutionCycle& cycle);
  void logPhysicalRejectionCells(const ProductionMppiExecutionCycle& cycle,
                                 const HorizonCandidate3D& candidate);
  bool retirePendingRouteRejectedByTransition(const ProductionMppiExecutionCycle& cycle,
                                              const HorizonCandidate3D& candidate);
  void releaseRouteRejectedByCertificationWhileStationary(
      const ProductionMppiExecutionCycle& cycle, const HorizonCandidate3D& candidate);
  [[nodiscard]] msg::MppiTrajectoryHorizon
  makeExecutionHorizon(const ProductionMppiExecutionCycle& cycle,
                       std::int64_t valid_until_ns, ProductionMppiExecutionMode mode,
                       ProductionMppiExecutionReason reason);
  [[nodiscard]] ProductionMppiHorizonCommitStatus
  commitAndPublishExecutionHorizon(const ProductionMppiExecutionCycle& cycle,
                                   const msg::MppiTrajectoryHorizon& horizon,
                                   ExecutionHorizonLeaseCandidate3D candidate);
  [[nodiscard]] ProductionMppiHorizonCommitStatus commitExecutionSnapshotHorizon(
      const ProductionMppiExecutionCycle& cycle,
      const std::shared_ptr<const ExecutionPlan3D>& expected,
      const ExecutionRouteTransitionResult3D& transition,
      const msg::MppiTrajectoryHorizon& horizon,
      const std::shared_ptr<const PendingCertifiedRoute3D>& expected_pending,
      const std::shared_ptr<const ExecutionPlan3D>& certification_snapshot,
      const std::shared_ptr<const ExecutionRouteTransitionResult3D>&
          progress_preparation,
      const std::shared_ptr<const CommittedExecutionAuthority3D>& expected_authority);
  // Retains the active finite path with a braking tail. When retention fails
  // because the active trajectory itself collides with raw or sensor evidence,
  // physically_rejected reports it so the caller fails closed instead of
  // letting the resident owner run on. resident_trajectory_clear reports the
  // other case: the path rebuilt from the measured state was refused while the
  // resident trajectory itself still sweeps clear of the newest evidence.
  [[nodiscard]] std::optional<ProductionMppiExecutionPublication>
  retainActiveFinitePath(const ProductionMppiExecutionCycle& cycle,
                         ProductionMppiExecutionReason replacement_failure_reason,
                         bool* physically_rejected = nullptr,
                         bool* resident_trajectory_clear = nullptr);
  [[nodiscard]] ProductionMppiExecutionPublication
  publishPositionHold(const ProductionMppiExecutionCycle& cycle,
                      const Point3& hold_position, ProductionMppiExecutionReason reason,
                      ExecutionHoldIntent3D intent);
  // physical_candidate_rejection: the replacement candidate was rejected by
  // raw or lidar collision evidence ahead of the vehicle. A resident owner is
  // never continued past physical evidence; the execution is revoked so the
  // offboard holds immediately.
  [[nodiscard]] ProductionMppiExecutionPublication
  publishNoExecutablePathHold(const ProductionMppiExecutionCycle& cycle,
                              ProductionMppiExecutionReason reason,
                              bool physical_candidate_rejection = false);
  // A vehicle at rest whose path has lost its claim on it, when no stop can be
  // flown and no revocation committed: an explicit stationary hold at the rest
  // position, so the offboard does not carry on along the last horizon it
  // accepted. Unpublished when the vehicle still moves.
  [[nodiscard]] ProductionMppiExecutionPublication
  publishRestHold(const ProductionMppiExecutionCycle& cycle,
                  ProductionMppiExecutionReason reason);
  // The single way a moving vehicle is brought to rest when no route-directed
  // horizon can be published: a finite braking trajectory from the exact
  // current state, validated against the newest evidence and published as the
  // planned horizon. Nothing about it survives its own completion; the next
  // certified route takes the vehicle from wherever it stopped.
  // braking_path_blocked reports a stop refused because the braking path
  // itself sweeps into occupied evidence, as opposed to one refused for the
  // clearance of its rest pose.
  [[nodiscard]] ProductionMppiExecutionPublication
  publishStopExecution(const ProductionMppiExecutionCycle& cycle,
                       ProductionMppiExecutionReason reason,
                       bool* braking_path_blocked = nullptr);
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
  // Revokes the resident goal hold once its waypoint is acknowledged, so the
  // successor leg activates from an empty execution base.
  void retireGoalHoldForSuccessorLeg();
  // True when the resident hold lease ends within two planning ticks (nominal
  // or measured), the point at which it must be re-leased to keep authority.
  [[nodiscard]] bool residentHoldLeaseNearExpiry(std::int64_t now_ns) const;
  [[nodiscard]] ProductionMppiExecutionPublication residentOwnerContinuation(
      ProductionMppiExecutionReason replacement_failure_reason, std::int64_t now_ns,
      const ProductionMppiExecutionPublication& unpublished_revocation,
      bool retire_route_on_expiry);
  [[nodiscard]] bool handleRequestedExecutionRevocation(std::int64_t now_ns);
  void publishFailClosedExecutionRevocation(ProductionMppiExecutionReason reason,
                                            std::int64_t now_ns);
  // When the optional nonphysical revocation policy is enabled, input callbacks
  // only enqueue a monotonic request. The planning thread owns the snapshot CAS
  // and ROS publication so epoch-reset handling cannot race a normal owner
  // commit. With the default policy, these advisory requests are ignored.
  void requestExecutionRevocation(ProductionMppiExecutionReason reason) noexcept;
  [[nodiscard]] ProductionMppiExecutionPublication
  publishExplicitHold(const ProductionMppiExecutionCycle& cycle,
                      const Point3& hold_position,
                      ProductionMppiExecutionReason reason);

  [[nodiscard]] ProductionMppiStability
  compareWithPrevious(const mppi::MppiTickResult& result) const;

  const ProductionMppiConfig config_;
  Point3 mission_goal_{216.0, 378.0, 18.0};
  std::int64_t last_rviz_stamp_ns_{0};
  std::int64_t last_diagnostics_info_stamp_ns_{0};
  std::optional<ConstrainedRouteObservation> last_route_constraint_observation_;

  std::unique_ptr<NavigationHealthSupervisor> navigation_health_supervisor_;
  std::unique_ptr<MissionWaypointSequence> mission_waypoint_sequence_;
  std::unique_ptr<MissionWaypointCaptureGate> mission_waypoint_capture_gate_;
  std::uint64_t mission_capture_continuity_breaks_{0U};
  // When the vehicle was last moving. A vehicle that has held still for
  // longer than the stall grace while carrying a route is not flying it; see
  // the stalled-route release in the planning tick.
  std::int64_t last_moving_stamp_ns_{0};
  // When a route held to a crawl by clearance in level flight was last
  // released for the planner's leg over the seen (the planning tick).
  std::int64_t last_constrained_leg_release_stamp_ns_{0};
  // Whether the planner's newest candidate is its leg over everything the
  // memory holds (K76): under a roof it holds none, and a route the
  // clearance law holds to a crawl there is the place's, not released.
  std::atomic<bool> planner_holds_leg_over_seen_{false};
  // The route the stall is being measured on; a new route restarts the clock.
  std::uint64_t last_moving_route_generation_{0U};
  std::int64_t last_planning_tick_entry_ns_{0};
  std::int64_t last_planning_tick_period_ns_{0};
  // Measured between one planned horizon's publication and the next's (K89).
  HorizonRenewalPromise horizon_renewal_promise_;
  std::uint64_t last_planned_publication_sequence_{0U};
  std::int64_t last_planned_publication_ns_{0};
  std::int64_t last_planned_valid_until_ns_{0};
  // Owner identity of the goal hold observed by the previous capture update,
  // so feedback for the lease a renewal just superseded still counts.
  std::uint64_t last_capture_hold_id_{0U};
  std::uint64_t last_capture_hold_sequence_{0U};
  const char* mission_capture_last_break_reason_{"none"};
  std::unique_ptr<BoundedWorkerPool> planning_worker_pool_;
  std::unique_ptr<BoundedWorkerPool> world_worker_pool_;
  // Wall time of the last publication sub-phases on the planning tick thread.
  std::chrono::steady_clock::time_point latest_publication_started_{};
  double latest_horizon_assembly_ms_{0.0};
  double latest_horizon_assemble_ms_{0.0};
  double latest_horizon_certification_ms_{0.0};
  double latest_horizon_lock_wait_ms_{0.0};
  double latest_horizon_revalidation_ms_{0.0};
  double latest_horizon_commit_ms_{0.0};
  double latest_horizon_wire_ms_{0.0};

  // What the latest refused commit measured, for the line of a stop refused at
  // its commit (roadmap item 43): the stage, the control evidence's clause,
  // the input's ages and the cycle's limits, the resident control's feedback
  // ages, whether the objective and the navigation were still current. A stop
  // the commit refuses hands a moving vehicle to the offboard's local hold.
  struct HorizonCommitRefusal {
    ExecutionHorizonCommitStatus3D status{
        ExecutionHorizonCommitStatus3D::kInvalidRequest};
    std::string_view stage;
    const char* control_clause{nullptr};
    const char* revalidation_clause{nullptr};
    const char* revalidation_view{nullptr};
    double input_pose_age_ms{-1.0};
    double input_control_age_ms{-1.0};
    double maximum_pose_age_ms{0.0};
    double maximum_control_age_ms{0.0};
    double feedback_source_age_ms{-1.0};
    double feedback_receive_age_ms{-1.0};
    bool objective_current{true};
    bool navigation_valid{true};
    bool navigation_yaw_rate_authoritative{true};
    bool navigation_frame_reset_unresolved{false};
  };

  HorizonCommitRefusal latest_commit_refusal_{};
  // Running counts the throttled lines carry, so that a series of refusals is
  // read whole from the lines printed.
  std::uint64_t stop_commit_refusals_{0U};
  std::uint64_t moving_revocations_{0U};
  std::unique_ptr<RouteLifecycleCoordinator3D> route_lifecycle_coordinator_;
  std::unique_ptr<PlanningCycleCoordinator3D> planning_cycle_coordinator_;
  std::unique_ptr<ExecutionHorizonAssembler3D> execution_horizon_assembler_;
  // Resident route generation already released after stationary candidates
  // were rejected by the route contract; one release per generation.
  std::uint64_t certification_release_route_generation_{0U};
  std::unique_ptr<MppiController3D> mppi_controller_;

  // Every writer that can change what a publication is allowed to claim enters
  // through this boundary, so the lock order lives in one ROS-free type.
  mutable ExecutionEvidenceBoundary3D evidence_boundary_;
  ProductionMppiNavigation navigation_{};
  bool navigation_revision_exhausted_{false};
  // Cleared by the memory's verdict on the reset (specification K77): a world
  // of another lineage, or a status of the same lineage after the reset.
  bool navigation_frame_reset_unresolved_{false};
  // The raw world's lineage when the frame reset was latched: a world of
  // another lineage is the memory rebuilt in the new frame (K77).
  std::uint64_t frame_reset_raw_producer_instance_id_{0U};
  // A reset of the autopilot's clock is a new frame whatever the memory
  // reads in the counters: its verdict is not taken for it.
  bool frame_reset_by_timestamp_epoch_{false};
  // The autopilot's reset counters are held against the first state the
  // stack accepted as authoritative, not the first message: an autopilot
  // aligning its estimator to a source it is still admitting resets its
  // frame before any state is good for control, and no frame the stack uses
  // exists yet. On the lidar-inertial profile the autopilot reset its
  // position to the external odometry four seconds after this node started
  // and, held against the first non-authoritative message, that reset kept
  // the navigation unavailable for the whole of r369.
  bool navigation_baseline_established_{false};
  ProductionMppiVehicleStatus vehicle_status_{};
  Px4TimestampEpochAdmissionState vehicle_status_timestamp_admission_{};
  bool vehicle_status_epoch_probation_{false};
  bool vehicle_status_revision_exhausted_{false};
  NavigationAngularDerivativeEstimator navigation_angular_derivative_estimator_{};
  std::uint64_t applied_control_discontinuity_generation_{0U};
  bool applied_control_discontinuity_generation_exhausted_{false};
  ExecutionHorizonWitnessState applied_control_admission_state_{};
  OffboardSessionAdmissionState offboard_session_admission_{};
  std::int64_t offboard_session_receive_stamp_ns_{0};
  std::optional<ProductionMppiCooperativeCommand> cooperative_command_;
  // Published as one immutable state so every reader observes the objective and
  // the tracking-route requirement produced by the same transition.
  std::atomic<std::shared_ptr<const ProductionNavigationObjectiveState>>
      navigation_objective_state_;
  Point3 objective_replan_anchor_{};
  std::int64_t objective_replan_stamp_ns_{0};

  std::atomic<std::uint64_t> observed_route_blocked_raw_revision_{0U};
  // The station the resident route's unexecuted suffix is blocked at on the
  // newest evidence, NaN when it is not; read by the replan snapshot.
  std::atomic<double> observed_route_blocked_station_m_{
      std::numeric_limits<double>::quiet_NaN()};
  std::atomic<std::uint64_t> observed_route_replan_dispatched_raw_revision_{0U};
  std::atomic<std::uint64_t> physical_trajectory_replan_route_generation_{0U};
  LatestSensorEvidenceAdmissionState3D latest_sensor_evidence_admission_state_{};
  std::atomic_bool latest_sensor_evidence_identity_conflicted_{false};
  std::atomic<std::shared_ptr<const VersionedLatestSensorEvidence3D>>
      latest_sensor_evidence_;
  bool launch_support_evaluated_{false};
  std::optional<ProprioceptiveFreeSpaceSeed3D> launch_support_seed_;
  std::optional<LaunchSupportContact3D> launch_support_contact_;
  std::atomic_bool vehicle_land_contact_received_{false};
  std::atomic_bool vehicle_land_contact_{false};
  std::atomic_bool launch_support_confirmed_by_land_detector_{false};
  std::atomic<std::uint64_t> rejected_lidar_obstacle_scans_{0U};
  // The transport hops into this node: the obstacle memory's snapshots and
  // deltas, and the latest sensor scan. The receive stamp of the last raw
  // update lets the tick split the observation age it reports.
  TransportLatencySamples raw_delivery_ms_;
  TransportLatencySamples lidar_delivery_ms_;
  std::atomic<std::int64_t> last_raw_receive_stamp_ns_{0};
  std::atomic_bool vehicle_navigation_ready_{false};
  std::atomic_bool world_ready_{false};
  std::unique_ptr<WorldPipeline3D> world_pipeline_;
  std::unique_ptr<RawWorldIngressRos3D> raw_world_ingress_;
  std::atomic<std::shared_ptr<const ProductionRouteActivationResult3D>>
      latest_route_pipeline_event_;

  std::optional<mppi::MppiTickResult> previous_result_;
  ExecutionSupervisor3D execution_supervisor_{};
  // Where the vehicle last came to rest for a rest hold, kept while it still
  // stands within the hold tolerance of it; see publishRestHold.
  LocalHoldPin rest_hold_anchor_;
  std::atomic<std::uint64_t> requested_execution_revocation_{0U};
  std::uint64_t handled_execution_revocation_request_{0U};
  std::optional<mppi::State> previous_predicted_next_state_;
  std::int64_t previous_prediction_stamp_ns_{0};
  ProductionMppiPredictionError latest_prediction_error_{};
  std::uint64_t execution_input_capture_sequence_{0U};
  std::uint64_t tick_sequence_{0U};
  std::uint64_t execution_horizon_sequence_{0U};
  ProductionMppiHorizonPublicationRecord latest_horizon_publication_{};
  // Newest planned-horizon identity the current offboard process reported.
  // Guarded by the input scope; replaced by every accepted horizon feedback.
  ProductionMppiHorizonAcknowledgement latest_horizon_acknowledgement_{};
  std::atomic<std::uint64_t> horizon_publications_{0U};
  std::atomic<std::uint64_t> horizon_commit_rejections_{0U};
  std::atomic<std::uint64_t> horizon_supersession_deferrals_{0U};
  std::atomic<std::uint64_t> horizon_supersession_grace_replacements_{0U};
  std::atomic<std::uint64_t> resident_owner_continuation_ticks_{0U};
  std::uint64_t execution_horizon_producer_instance_id_{0U};
  std::uint64_t navigation_health_producer_instance_id_{0U};
  std::uint64_t navigation_health_sequence_{0U};
  std::optional<NavigationHealthAssessment> last_navigation_health_assessment_;
  std::uint64_t mission_waypoint_acknowledgement_sequence_{0U};
  std::int64_t last_summary_stamp_ns_{0};
  std::unique_ptr<NavigationDiagnosticsSink> diagnostics_sink_;

  rclcpp::CallbackGroup::SharedPtr input_callback_group_;
  rclcpp::CallbackGroup::SharedPtr sensor_evidence_callback_group_;
  rclcpp::CallbackGroup::SharedPtr world_input_callback_group_;
  rclcpp::CallbackGroup::SharedPtr planning_callback_group_;
  std::unique_ptr<AutopilotStateSource> autopilot_state_source_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr navigation_readiness_sub_;
  rclcpp::Subscription<msg::RawObstacleSnapshot3D>::SharedPtr raw_snapshot_3d_sub_;
  rclcpp::Subscription<msg::RawObstacleDelta3D>::SharedPtr raw_delta_3d_sub_;
  rclcpp::Subscription<msg::LatestSensorObstacleScan>::SharedPtr
      latest_sensor_obstacle_scan_sub_;
  // The bodies the memory follows moving (roadmap item 21, K66), the
  // newest reading, for the speed policy.
  rclcpp::Subscription<msg::MovingBodyEvidence3D>::SharedPtr moving_body_evidence_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr light_headroom_sub_;
  std::atomic<double> light_headroom_{1.0};
  std::atomic<std::int64_t> light_headroom_stamp_ns_{0};

  // The latest headroom while it is fresh: a frame's, a few periods of the
  // pair's 7.5 Hz old at most.
  [[nodiscard]] std::optional<double>
  latestLightHeadroom(const std::int64_t now_ns) const {
    constexpr std::int64_t kFreshNs{600'000'000};
    const std::int64_t stamp_ns =
        light_headroom_stamp_ns_.load(std::memory_order_relaxed);
    if (stamp_ns <= 0 || now_ns - stamp_ns > kFreshNs) {
      return std::nullopt;
    }
    return light_headroom_.load(std::memory_order_relaxed);
  }

  // Roadmap item 29: what the carried light's driver reads of its output,
  // published ten times a second; none without a light.
  // Roadmap item 18 stage 0b: the depth the pair's silence ahead bounds a
  // motion along the heading by (NaN: none), fresh as the headroom is.
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr silent_range_sub_;
  std::atomic<double> silent_range_{std::numeric_limits<double>::quiet_NaN()};
  std::atomic<std::int64_t> silent_range_stamp_ns_{0};

  [[nodiscard]] std::optional<double>
  latestSilentRange(const std::int64_t now_ns) const {
    constexpr std::int64_t kFreshNs{600'000'000};
    const std::int64_t stamp_ns =
        silent_range_stamp_ns_.load(std::memory_order_relaxed);
    const double range_m = silent_range_.load(std::memory_order_relaxed);
    if (stamp_ns <= 0 || now_ns - stamp_ns > kFreshNs || !std::isfinite(range_m)) {
      return std::nullopt;
    }
    return range_m;
  }

  // Roadmap item 31 (K46): the depth the pair's frame is empty to under a
  // sound light, a void frame (NaN: none), fresh as the silent range is.
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr void_range_sub_;
  std::atomic<double> void_range_{std::numeric_limits<double>::quiet_NaN()};
  std::atomic<std::int64_t> void_range_stamp_ns_{0};

  [[nodiscard]] std::optional<double> latestVoidRange(const std::int64_t now_ns) const {
    constexpr std::int64_t kFreshNs{600'000'000};
    const std::int64_t stamp_ns = void_range_stamp_ns_.load(std::memory_order_relaxed);
    const double range_m = void_range_.load(std::memory_order_relaxed);
    if (stamp_ns <= 0 || now_ns - stamp_ns > kFreshNs || !std::isfinite(range_m)) {
      return std::nullopt;
    }
    return range_m;
  }

  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr light_reading_sub_;
  std::atomic<double> light_reading_{0.0};
  std::atomic<std::int64_t> light_reading_stamp_ns_{0};

  [[nodiscard]] std::optional<double>
  latestLightReading(const std::int64_t now_ns) const {
    constexpr std::int64_t kFreshNs{1'000'000'000};
    const std::int64_t stamp_ns =
        light_reading_stamp_ns_.load(std::memory_order_relaxed);
    if (stamp_ns <= 0 || now_ns - stamp_ns > kFreshNs) {
      return std::nullopt;
    }
    return light_reading_.load(std::memory_order_relaxed);
  }

  rclcpp::Subscription<msg::ObstacleMemoryStatus>::SharedPtr memory_status_sub_;
  rclcpp::Subscription<msg::MppiControlFeedback>::SharedPtr applied_control_sub_;
  rclcpp::Subscription<msg::NavigationObjective>::SharedPtr navigation_objective_sub_;
  rclcpp::Subscription<msg::CooperativeManeuverCommand>::SharedPtr
      cooperative_command_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr world_readiness_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr planner_health_pub_;
  rclcpp::Publisher<msg::NavigationHealth>::SharedPtr navigation_health_pub_;
  rclcpp::Publisher<msg::NavigationProgress>::SharedPtr navigation_progress_pub_;
  std::int64_t last_navigation_progress_ns_{0};
  rclcpp::Publisher<msg::MppiTrajectoryHorizon>::SharedPtr execution_horizon_pub_;
  rclcpp::Publisher<msg::MissionWaypointAcknowledgement>::SharedPtr
      mission_waypoint_acknowledgement_pub_;
  rclcpp::Publisher<msg::CooperativePassageIntent>::SharedPtr
      cooperative_passage_state_pub_;
  rclcpp::TimerBase::SharedPtr planning_start_timer_;
  rclcpp::TimerBase::SharedPtr planning_timer_;
  std::unique_ptr<StepAcknowledger> step_acknowledger_;

  // Roadmap item 36: under the step acknowledgement every stamped input is
  // read at the tick a step after its stamp, whichever step it arrived in
  // (the autopilot's samples over its bridge, the memory's snapshot, delta,
  // latest scan and status): two flights with the same seeds read their first
  // tick 1.3 mm apart (r2881, r2883), and with the autopilot's samples held
  // alone one twin's first tick read the memory's snapshot a step ahead of
  // the other's (r2908, r2909). The inputs arrive on their own callback
  // groups and are read on the planning timer's.
  struct HeldInput {
    std::int64_t stamp_ns;
    std::function<void()> read;
  };

  std::int64_t step_period_ns_{0};
  std::mutex held_inputs_mutex_;
  std::deque<HeldInput> held_inputs_;
  bool holdInput(std::int64_t stamp_ns, std::function<void()> read);
  void releaseHeldInputs(std::int64_t tick_entry_ns);
  void waitForPoolsIdle();
  rclcpp::TimerBase::SharedPtr planner_health_timer_;
};

} // namespace drone_city_nav
