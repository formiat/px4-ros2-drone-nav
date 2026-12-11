#include "mission_monitor_node.hpp"
#include "mission_monitor_node_internal.hpp"

namespace drone_city_nav {

using namespace mission_monitor_node_internal;

// The operator's channel: the commands the monitor takes and what each does to the
// mission (moved whole on 2026-11-02, the source size contract).

void MissionMonitorNode::onOperatorCommand(const std::string& text) {
  const std::optional<OperatorCommand> command = parseOperatorCommand(text);
  if (!command.has_value() || result_reported_) {
    return;
  }
  if (!navigation_mission_ready_) {
    // The flight supervisor has answered the station for it already: the
    // newest command that comes before the mission is ready is kept and
    // taken at readiness (r5140: a patrol sent while the planner sought its
    // first route for 42 s was dropped, and the vehicle flew the scenario's
    // own goal and landed there).
    held_operator_command_ = text;
    RCLCPP_WARN(get_logger(),
                "OPERATOR_COMMAND held=true reason=mission_not_ready command='%s'",
                text.c_str());
    return;
  }
  RCLCPP_WARN(get_logger(), "OPERATOR_COMMAND accepted=true command='%s'",
              text.c_str());
  publishMissionEvent("OPERATOR_COMMAND " + text);
  // Any command but a new patrol ends the patrol (K31 as before).
  patrol_ = false;
  patrol_waiting_ = false;
  switch (command->kind) {
    case OperatorCommandKind::kStop:
      operator_hold_ = true;
      publishObjective(latest_map_position_, nextObjectiveEpoch(), 1U, true);
      break;
    case OperatorCommandKind::kGoal:
      flyTo(command->goal);
      break;
    case OperatorCommandKind::kPatrol:
      patrol_ = true;
      patrol_route_ = command->route;
      patrol_laps_ = command->laps;
      patrol_period_s_ = command->period_s;
      patrol_lap_ = 1U;
      patrol_point_ = 0U;
      patrol_lap_started_ns_ = now().nanoseconds();
      RCLCPP_INFO(get_logger(), "PATROL started=true points=%zu laps=%u period_s=%.1f",
                  patrol_route_.size(), patrol_laps_, patrol_period_s_);
      patrolEvent("PATROL_LAP started=true lap=1");
      flyTo(patrol_route_.front());
      break;
    case OperatorCommandKind::kInspect:
      // The inspection mission's from here on (it echoes this command): the
      // mission is a survey's, its goals held when reached and its return
      // home its end; the vehicle holds where it is until its first goal.
      survey_ = true;
      operator_hold_ = true;
      publishObjective(latest_map_position_, nextObjectiveEpoch(), 1U, true);
      break;
    case OperatorCommandKind::kHome:
      operator_hold_ = false;
      static_cast<void>(
          substituteGoalWithStart(command->home_trigger, now().nanoseconds()));
      break;
    case OperatorCommandKind::kLand:
      operator_landing_ = true;
      break;
  }
}

void MissionMonitorNode::flyTo(const Point3& goal) {
  operator_hold_ = false;
  goal_substituted_ = false;
  // A new one-waypoint mission: the admission of acknowledgements starts
  // over, or the planner's acknowledgements of it are stale after a
  // terminal one accepted before (r2805: the survey's home never
  // reported, 352 acknowledgements of the start rejected).
  waypoint_acknowledgement_admission_ = MissionWaypointAcknowledgementAdmissionState{};
  waypoints_ = {goal};
  goal_ = Point2{goal.x, goal.y};
  active_waypoint_index_ = 0U;
  completed_waypoint_count_ = 0U;
  minimum_goal_distance_m_ = std::numeric_limits<double>::infinity();
  publishObjective(goal, nextObjectiveEpoch(), 1U, false);
}

bool MissionMonitorNode::advancePatrol() {
  if (!patrol_ || goal_substituted_) {
    return false;
  }
  patrolEvent("PATROL_POINT_REACHED lap=" + std::to_string(patrol_lap_) +
              " point=" + std::to_string(patrol_point_));
  if (++patrol_point_ < patrol_route_.size()) {
    flyTo(patrol_route_[patrol_point_]);
    return true;
  }
  patrolEvent("PATROL_LAP done=true lap=" + std::to_string(patrol_lap_));
  if (patrol_laps_ != 0U && patrol_lap_ >= patrol_laps_) {
    patrol_ = false;
    return false;
  }
  // The next lap waits for its period where the last point was reached: the
  // planner holds a reached goal (as between the survey's goals).
  ++patrol_lap_;
  patrol_point_ = 0U;
  patrol_waiting_ = true;
  resumePatrolLap();
  return true;
}

void MissionMonitorNode::patrolEvent(const std::string& event) {
  RCLCPP_INFO(get_logger(), "%s", event.c_str());
  publishMissionEvent(event);
}

void MissionMonitorNode::resumePatrolLap() {
  if (!patrol_ || !patrol_waiting_ || goal_substituted_) {
    return;
  }
  const std::int64_t now_ns = now().nanoseconds();
  if (static_cast<double>(now_ns - patrol_lap_started_ns_) * 1.0e-9 <
      patrol_period_s_) {
    return;
  }
  patrol_waiting_ = false;
  patrol_lap_started_ns_ = now_ns;
  patrolEvent("PATROL_LAP started=true lap=" + std::to_string(patrol_lap_));
  flyTo(patrol_route_.front());
}

} // namespace drone_city_nav
