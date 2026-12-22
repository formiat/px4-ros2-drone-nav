#include "drone_city_nav/supervised_rung.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace drone_city_nav {
namespace {

using State = msg::FlightSupervisorState;

[[nodiscard]] State declared(const std::uint8_t rung, const std::uint8_t cause) {
  State state;
  state.rung = rung;
  state.cause = cause;
  return state;
}

// Specification K104: the supervisor's own silence is rung 1 past 1.0 s and
// rung 2 past 5.0 s, whatever it declared last; a supervisor never heard is
// silent from the start.
TEST(SupervisedRung, TheSupervisorsSilenceIsARung) {
  const State quiet = declared(0U, State::CAUSE_NONE);
  EXPECT_EQ(supervisedRung(0.25, quiet, 1.0, 5.0), 0U);
  EXPECT_EQ(supervisedRung(1.0, quiet, 1.0, 5.0), 0U);
  EXPECT_EQ(supervisedRung(1.02, quiet, 1.0, 5.0), 1U);
  EXPECT_EQ(supervisedRung(4.98, quiet, 1.0, 5.0), 1U);
  EXPECT_EQ(supervisedRung(5.0, quiet, 1.0, 5.0), 2U);
  EXPECT_EQ(supervisedRung(std::numeric_limits<double>::infinity(), quiet, 1.0, 5.0),
            2U);
  EXPECT_EQ(supervisedRung(std::nan(""), quiet, 1.0, 5.0), 1U);
  EXPECT_STREQ(supervisedRungReason(1.02, quiet, 1.0), "supervisor_lost");
}

// A declared rung is flown for the planner, the memory, the monitor and the
// safety area (specification K131), and left with the declaration; the
// estimator's and the offboard's are not the executor's to fly.
TEST(SupervisedRung, ADeclaredRungIsFlownByItsCause) {
  for (const std::uint8_t cause : {State::CAUSE_PLANNER, State::CAUSE_OBSTACLE_MEMORY,
                                   State::CAUSE_MISSION_MONITOR, State::CAUSE_AREA}) {
    EXPECT_EQ(supervisedRung(0.1, declared(1U, cause), 1.0, 5.0), 1U);
    EXPECT_EQ(supervisedRung(0.1, declared(2U, cause), 1.0, 5.0), 2U);
    EXPECT_EQ(supervisedRung(0.1, declared(0U, cause), 1.0, 5.0), 0U);
  }
  EXPECT_EQ(supervisedRung(0.1, declared(3U, State::CAUSE_ESTIMATOR), 1.0, 5.0), 0U);
  EXPECT_EQ(supervisedRung(0.1, declared(2U, State::CAUSE_OFFBOARD), 1.0, 5.0), 0U);
  EXPECT_STREQ(
      supervisedRungReason(0.1, declared(2U, State::CAUSE_OBSTACLE_MEMORY), 1.0),
      "memory_lost");
  EXPECT_STREQ(
      supervisedRungReason(0.1, declared(1U, State::CAUSE_MISSION_MONITOR), 1.0),
      "monitor_lost");
  EXPECT_STREQ(supervisedRungReason(0.1, declared(1U, State::CAUSE_PLANNER), 1.0),
               "planner_lost");
  EXPECT_STREQ(supervisedRungReason(0.1, declared(1U, State::CAUSE_AREA), 1.0),
               "area_left");
}

} // namespace
} // namespace drone_city_nav
