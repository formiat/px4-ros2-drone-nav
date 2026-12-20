#pragma once

#include "drone_city_nav/types.hpp"

#include <cmath>
#include <cstdint>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace drone_city_nav {

// The operator's commands to a flying vehicle (roadmap item 27 block 1,
// specification K31), on the one channel a goal enters the mission by:
// "stop" holds where the vehicle is, "land" lands it there, "home" gives the
// goal up for the start by the way it came (K20), "goal X Y Z" flies to a new
// goal in the map frame, "patrol LAPS PERIOD X Y Z ..." flies the route of
// points LAPS times (0: until told otherwise), a lap's start no sooner than
// PERIOD seconds of the vehicle's clock after the last one's (0: at once), and
// lands after the last lap (roadmap item 47), "inspect XMIN YMIN ZMIN XMAX YMAX
// ZMAX DISTANCE [NX NY NZ]" looks at the measured surfaces of the object in
// the box from DISTANCE metres, at every face of it or, with a normal, at the
// face that looks that way (roadmap item 47; the inspection mission's, which
// the monitor holds for). The flight supervisor turns the
// vehicle home on the same channel and names why: "home main_battery" (K32),
// "home station_lost" (K104).
enum class OperatorCommandKind : std::uint8_t {
  kStop,
  kLand,
  kHome,
  kGoal,
  kPatrol,
  kInspect
};

struct OperatorCommand {
  OperatorCommandKind kind{OperatorCommandKind::kStop};
  Point3 goal{};
  // Who gave the goal up, as the mission's event names it.
  const char* home_trigger{"operator"};
  // The patrol's route, its laps and the period between its laps' starts.
  std::vector<Point3> route{};
  unsigned laps{0U};
  double period_s{0.0};
  // The inspection's object (its box) and the distance it is looked at from.
  Point3 box_minimum{};
  Point3 box_maximum{};
  double distance_m{0.0};
  // The face the operator means, by its unit normal; none: every face.
  std::optional<Vec3> face{};
};

[[nodiscard]] inline std::optional<OperatorCommand>
parseOperatorCommand(const std::string& text) {
  std::istringstream words{text};
  std::string verb;
  words >> verb;
  if (verb == "home") {
    std::string trigger;
    std::string rest;
    if (!(words >> trigger)) {
      return OperatorCommand{.kind = OperatorCommandKind::kHome};
    }
    if ((words >> rest) || (trigger != "main_battery" && trigger != "station_lost")) {
      return std::nullopt;
    }
    return OperatorCommand{.kind = OperatorCommandKind::kHome,
                           .home_trigger = trigger == "main_battery" ? "main_battery"
                                                                     : "station_lost"};
  }
  if (verb == "stop" || verb == "land") {
    std::string rest;
    if (words >> rest) {
      return std::nullopt;
    }
    return OperatorCommand{.kind = verb == "stop" ? OperatorCommandKind::kStop
                                                  : OperatorCommandKind::kLand};
  }
  if (verb == "goal") {
    Point3 goal{};
    std::string rest;
    if (!(words >> goal.x >> goal.y >> goal.z) || (words >> rest) ||
        !std::isfinite(goal.x) || !std::isfinite(goal.y) || !std::isfinite(goal.z)) {
      return std::nullopt;
    }
    return OperatorCommand{.kind = OperatorCommandKind::kGoal, .goal = goal};
  }
  if (verb == "patrol") {
    double laps{0.0};
    double period_s{0.0};
    if (!(words >> laps >> period_s) || !std::isfinite(laps) || laps < 0.0 ||
        laps != std::floor(laps) || laps > 1.0e6 || !std::isfinite(period_s) ||
        period_s < 0.0) {
      return std::nullopt;
    }
    std::vector<Point3> route;
    Point3 point{};
    while (words >> point.x) {
      if (!(words >> point.y >> point.z) || !std::isfinite(point.x) ||
          !std::isfinite(point.y) || !std::isfinite(point.z)) {
        return std::nullopt;
      }
      route.push_back(point);
    }
    if (route.empty() || !words.eof()) {
      return std::nullopt;
    }
    return OperatorCommand{.kind = OperatorCommandKind::kPatrol,
                           .route = std::move(route),
                           .laps = static_cast<unsigned>(laps),
                           .period_s = period_s};
  }
  if (verb == "inspect") {
    OperatorCommand inspect{.kind = OperatorCommandKind::kInspect};
    Point3& low = inspect.box_minimum;
    Point3& high = inspect.box_maximum;
    if (!(words >> low.x >> low.y >> low.z >> high.x >> high.y >> high.z >>
          inspect.distance_m)) {
      return std::nullopt;
    }
    Vec3 normal{};
    if (words >> normal.x) {
      const double length = (words >> normal.y >> normal.z)
                                ? std::hypot(normal.x, normal.y, normal.z)
                                : 0.0;
      if (!std::isfinite(length) || !(length > 0.0)) {
        return std::nullopt;
      }
      inspect.face = Vec3{normal.x / length, normal.y / length, normal.z / length};
    }
    words.clear();
    std::string rest;
    if ((words >> rest) || !std::isfinite(low.x) || !std::isfinite(low.y) ||
        !std::isfinite(low.z) || !std::isfinite(high.x) || !std::isfinite(high.y) ||
        !std::isfinite(high.z) || !(low.x < high.x) || !(low.y < high.y) ||
        !(low.z < high.z) || !std::isfinite(inspect.distance_m) ||
        !(inspect.distance_m > 0.0)) {
      return std::nullopt;
    }
    return inspect;
  }
  return std::nullopt;
}

} // namespace drone_city_nav
