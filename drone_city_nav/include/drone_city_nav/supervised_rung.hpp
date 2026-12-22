#pragma once

#include "drone_city_nav/msg/flight_supervisor_state.hpp"

#include <algorithm>
#include <cstdint>

namespace drone_city_nav {

// The rung of the failsafe ladder (specification K90) the executor flies for
// the flight supervisor (K104). The supervisor's own silence is a rung: 1 past
// `timeout_s`, 2 past `land_after_s`. A declared rung is flown when its cause
// is a process the vehicle flies by (the planner, the obstacle memory, the
// mission monitor) or the safety area the vehicle is outside (K131), as rung
// 1 or 2. One caused by the estimator is not: the
// executor reads the same source itself, and rung 3 is its reflex. One caused
// by the offboard speaks of the process that reads it.
[[nodiscard]] inline std::uint8_t
supervisedRung(const double silence_s, const msg::FlightSupervisorState& declared,
               const double timeout_s, const double land_after_s) noexcept {
  if (!(silence_s <= timeout_s)) {
    return silence_s >= land_after_s ? 2U : 1U;
  }
  using State = msg::FlightSupervisorState;
  const bool flown = declared.cause == State::CAUSE_PLANNER ||
                     declared.cause == State::CAUSE_OBSTACLE_MEMORY ||
                     declared.cause == State::CAUSE_MISSION_MONITOR ||
                     declared.cause == State::CAUSE_AREA;
  return flown ? std::min<std::uint8_t>(declared.rung, 2U) : 0U;
}

// The word the ladder's events name the rung's cause by.
[[nodiscard]] inline const char*
supervisedRungReason(const double silence_s, const msg::FlightSupervisorState& declared,
                     const double timeout_s) noexcept {
  if (!(silence_s <= timeout_s)) {
    return "supervisor_lost";
  }
  using State = msg::FlightSupervisorState;
  return declared.cause == State::CAUSE_OBSTACLE_MEMORY   ? "memory_lost"
         : declared.cause == State::CAUSE_MISSION_MONITOR ? "monitor_lost"
         : declared.cause == State::CAUSE_AREA            ? "area_left"
                                                          : "planner_lost";
}

} // namespace drone_city_nav
