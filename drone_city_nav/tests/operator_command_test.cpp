#include "drone_city_nav/operator_command.hpp"

#include <gtest/gtest.h>

#include <string>

namespace drone_city_nav {
namespace {

// A command that must be read: one that is not fails the test and gives a
// goal, which no test here expects from a command without coordinates.
[[nodiscard]] OperatorCommand read(const std::string& text) {
  const std::optional<OperatorCommand> command = parseOperatorCommand(text);
  EXPECT_TRUE(command.has_value()) << text;
  return command.value_or(OperatorCommand{.kind = OperatorCommandKind::kGoal});
}

TEST(OperatorCommand, TheFourCommandsAreReadAndNothingElse) {
  EXPECT_EQ(read("stop").kind, OperatorCommandKind::kStop);
  EXPECT_EQ(read("land").kind, OperatorCommandKind::kLand);
  EXPECT_EQ(read("home").kind, OperatorCommandKind::kHome);
  const OperatorCommand goal = read("goal 63.0 23.9 12.6");
  EXPECT_EQ(goal.kind, OperatorCommandKind::kGoal);
  EXPECT_DOUBLE_EQ(goal.goal.y, 23.9);
  EXPECT_FALSE(parseOperatorCommand("goal 1 2").has_value());
  EXPECT_FALSE(parseOperatorCommand("goal 1 2 nan").has_value());
  EXPECT_FALSE(parseOperatorCommand("land now").has_value());
  EXPECT_FALSE(parseOperatorCommand("arm").has_value());
  EXPECT_FALSE(parseOperatorCommand("").has_value());
}

// The supervisor's returns name who gave the goal up (specification K32,
// K104); the operator's own names nobody else, and no other word is read.
TEST(OperatorCommand, HomeNamesWhoTurnedTheVehicle) {
  EXPECT_STREQ(read("home").home_trigger, "operator");
  const OperatorCommand battery = read("home main_battery");
  EXPECT_EQ(battery.kind, OperatorCommandKind::kHome);
  EXPECT_STREQ(battery.home_trigger, "main_battery");
  EXPECT_STREQ(read("home station_lost").home_trigger, "station_lost");
  EXPECT_FALSE(parseOperatorCommand("home now").has_value());
  EXPECT_FALSE(parseOperatorCommand("home main_battery now").has_value());
}

// The patrol (roadmap item 47): its laps, the period between its laps'
// starts and a route of whole points; nothing else is a patrol.
TEST(OperatorCommand, APatrolCarriesItsLapsPeriodAndRoute) {
  const OperatorCommand patrol = read("patrol 3 120 0.75 21.25 9.5 63.0 23.9 12.6");
  EXPECT_EQ(patrol.kind, OperatorCommandKind::kPatrol);
  EXPECT_EQ(patrol.laps, 3U);
  EXPECT_DOUBLE_EQ(patrol.period_s, 120.0);
  ASSERT_EQ(patrol.route.size(), 2U);
  EXPECT_DOUBLE_EQ(patrol.route[1].x, 63.0);
  EXPECT_DOUBLE_EQ(patrol.route[0].z, 9.5);
  EXPECT_EQ(read("patrol 0 0 1 2 3").laps, 0U);
  EXPECT_FALSE(parseOperatorCommand("patrol 3 0").has_value());
  EXPECT_FALSE(parseOperatorCommand("patrol 3 0 1 2").has_value());
  EXPECT_FALSE(parseOperatorCommand("patrol 2.5 0 1 2 3").has_value());
  EXPECT_FALSE(parseOperatorCommand("patrol -1 0 1 2 3").has_value());
  EXPECT_FALSE(parseOperatorCommand("patrol 3 -5 1 2 3").has_value());
  EXPECT_FALSE(parseOperatorCommand("patrol 3 0 1 2 3 x").has_value());
  EXPECT_FALSE(parseOperatorCommand("patrol 3 0 1 2 nan").has_value());
}

// The inspection: a box with its minimum first, on every axis, and a positive
// distance; nothing else is an inspection.
TEST(OperatorCommand, AnInspectionCarriesItsBoxAndDistance) {
  const OperatorCommand inspect = read("inspect 2 39 10 8 40.5 14 1.5");
  EXPECT_EQ(inspect.kind, OperatorCommandKind::kInspect);
  EXPECT_DOUBLE_EQ(inspect.box_minimum.y, 39.0);
  EXPECT_DOUBLE_EQ(inspect.box_maximum.x, 8.0);
  EXPECT_DOUBLE_EQ(inspect.box_maximum.z, 14.0);
  EXPECT_DOUBLE_EQ(inspect.distance_m, 1.5);
  EXPECT_FALSE(parseOperatorCommand("inspect 2 39 10 8 40.5 14").has_value());
  EXPECT_FALSE(parseOperatorCommand("inspect 8 39 10 2 40.5 14 1.5").has_value());
  EXPECT_FALSE(parseOperatorCommand("inspect 2 39 10 8 39 14 1.5").has_value());
  EXPECT_FALSE(parseOperatorCommand("inspect 2 39 10 8 40.5 14 0").has_value());
  // Every face unless one is named by its normal, of any length.
  EXPECT_FALSE(inspect.face.has_value());
  const OperatorCommand faced = read("inspect 2 39 10 8 40.5 14 1.5 0 -2 0");
  ASSERT_TRUE(faced.face.has_value());
  const Vec3 face = faced.face.value_or(Vec3{});
  EXPECT_DOUBLE_EQ(face.x, 0.0);
  EXPECT_DOUBLE_EQ(face.y, -1.0);
  EXPECT_DOUBLE_EQ(face.z, 0.0);
  EXPECT_DOUBLE_EQ(faced.distance_m, 1.5);
  EXPECT_FALSE(parseOperatorCommand("inspect 2 39 10 8 40.5 14 1.5 0 -1").has_value());
  EXPECT_FALSE(parseOperatorCommand("inspect 2 39 10 8 40.5 14 1.5 0 0 0").has_value());
  EXPECT_FALSE(
      parseOperatorCommand("inspect 2 39 10 8 40.5 14 1.5 0 -1 0 1").has_value());
  EXPECT_FALSE(parseOperatorCommand("inspect 2 39 10 8 40.5 14 1.5 hall").has_value());
  EXPECT_FALSE(parseOperatorCommand("inspect 2 39 10 8 40.5 14 1.5 x").has_value());
  EXPECT_FALSE(parseOperatorCommand("inspect 2 39 nan 8 40.5 14 1.5").has_value());
}

} // namespace
} // namespace drone_city_nav
