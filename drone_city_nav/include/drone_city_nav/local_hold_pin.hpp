#pragma once

#include "drone_city_nav/execution_plan_3d.hpp"
#include "drone_city_nav/types.hpp"

#include <cmath>
#include <cstdint>
#include <optional>

namespace drone_city_nav {

// The position the offboard's local hold pins the vehicle to while nothing
// owns its motion. The pin survives a horizon that takes the vehicle nowhere:
// it is judged against the vehicle when the hold is next needed, kept while
// the vehicle still stands within the stationary tolerance of it and replaced
// only once a horizon has actually carried the vehicle away. Re-pinned at
// every revocation instead, a run of short-lived horizons walked the hold a
// few centimetres at a time, and one recorded flight ratcheted twenty
// centimetres into a wall it had come to rest a hull's width from, while
// supposedly holding.
//
// The brake into the hold names no place to stop at (specification K98), so the
// vehicle rests a stopping distance past the pin. From that rest the
// hold draws it back to the pin (`rest`, `retreat`), a step at a time: the pin
// is the last place the vehicle held a motion somebody answered for, and the
// rest lies nearer whatever the motion was revoked for, by as much as the
// brake took. Named at once from the rest, the pin 20 m behind a brake from
// 11.5 m/s had the position hold and the brake take the vehicle in turns
// (r4436); held where it rested, a vehicle stopped within a rotor's reach of
// a platform touched it eight tenths of a second later (r4487).
class LocalHoldPin final {
public:
  // Takes the hold at `position`, keeping a pin the vehicle still stands on
  // and replacing one it has left. True when the pin is new. A hold taken
  // anew begins with its brake again, whatever the last one came to.
  bool acquire(const Point3& position) noexcept {
    if (!lease_active_) {
      place_.reset();
      if (pin_.has_value() &&
          std::hypot(position.x - pin_->x, position.y - pin_->y, position.z - pin_->z) >
              kStationaryExecutionHoldPositionToleranceM) {
        pin_.reset();
      }
    }
    lease_active_ = true;
    if (pin_.has_value()) {
      return false;
    }
    pin_ = position;
    return true;
  }

  // The vehicle has come to rest in the hold, at `position`: the retreat to
  // the pin begins there. Later rests of the same hold change nothing.
  void rest(const Point3& position) noexcept {
    if (pin_.has_value() && !place_.has_value()) {
      place_ = position;
    }
  }

  [[nodiscard]] bool rested() const noexcept {
    return place_.has_value();
  }

  // Where the hold stands now: `step_m` nearer the pin than it last stood,
  // and the pin once it is reached.
  [[nodiscard]] Point3 retreat(const double step_m) noexcept {
    if (!pin_.has_value()) {
      return Point3{};
    }
    if (!place_.has_value()) {
      return *pin_;
    }
    const double left_m =
        std::hypot(pin_->x - place_->x, pin_->y - place_->y, pin_->z - place_->z);
    if (left_m <= step_m || left_m <= 0.0) {
      place_ = pin_;
    } else if (step_m > 0.0) {
      const double share = step_m / left_m;
      place_ = Point3{place_->x + (pin_->x - place_->x) * share,
                      place_->y + (pin_->y - place_->y) * share,
                      place_->z + (pin_->z - place_->z) * share};
    }
    return place_.value_or(*pin_);
  }

  // The autopilot's estimate jumped by `jump` under a vehicle that did not
  // move: the pin and the place the hold stands at are places in the
  // autopilot's frame and go with it. Left where they were, a hold at rest
  // sent the vehicle 5.7 m down into the ground when the height estimate
  // jumped back from a reset (r4730, a flight the host had voided).
  void shift(const Vec3& jump) noexcept {
    if (pin_.has_value()) {
      pin_ = Point3{pin_->x + jump.x, pin_->y + jump.y, pin_->z + jump.z};
    }
    if (place_.has_value()) {
      place_ = Point3{place_->x + jump.x, place_->y + jump.y, place_->z + jump.z};
    }
  }

  // The hold is no longer the setpoint in force -- a horizon took the vehicle
  // over. The pin is kept for the next acquire to judge.
  void release() noexcept {
    lease_active_ = false;
  }

  void reset() noexcept {
    pin_.reset();
    place_.reset();
    lease_active_ = false;
  }

  [[nodiscard]] const std::optional<Point3>& pin() const noexcept {
    return pin_;
  }

private:
  std::optional<Point3> pin_;
  std::optional<Point3> place_;
  bool lease_active_{false};
};

// The place a run of commands of rest keeps. While the stack has nothing for
// the vehicle to fly it sends holds at the place the vehicle stands and
// planned horizons of no motion that begin at its measured position, each one
// anew: a bias of the autopilot's velocity estimate then carries the vehicle,
// and every command follows it. One vehicle waiting for a walking body rose
// 0.33 m in 8 s under such commands, the autopilot reading 0.03 to 0.13 m/s
// downwards the while, and met a ceiling (r4557). The first place of the run
// is kept while the commands that follow stay within the stationary
// tolerance of it, so the autopilot's position loop holds the bias at its
// own error; a command farther off is a new place, and a command of motion
// ends the run (`release`).
class RestAnchor final {
public:
  [[nodiscard]] Point3 keep(const Point3& commanded) noexcept {
    if (!anchor_.has_value() ||
        std::hypot(commanded.x - anchor_->x, commanded.y - anchor_->y,
                   commanded.z - anchor_->z) >
            kStationaryExecutionHoldPositionToleranceM) {
      anchor_ = commanded;
    }
    return anchor_.value_or(commanded);
  }

  void release() noexcept {
    anchor_.reset();
  }

private:
  std::optional<Point3> anchor_;
};

// Whether the estimate moves under a vehicle that stands (specification
// K136). A disarmed vehicle does not move by itself: an estimate that reads a
// speed there is wrong, and a flight begun on it lifts the vehicle off a
// place it is not at. A lidar estimate that took a level the autopilot had
// lost on its pad left the pad at 0.5 to 0.8 m/s with the vehicle standing,
// the vehicle was armed on it and put a rotor on the ground 2.3 s after the
// liftoff (the flight of CI's run 51920862486; 0.00 to 0.02 m/s at a sound
// start). The estimate is moving above the stationary tolerance, and for a
// second after it last was: it has to stand, not to cross nought.
class RestingEstimate final {
public:
  // One control tick of a disarmed vehicle before its flight.
  [[nodiscard]] bool moving(const std::int64_t now_ns,
                            const double speed_mps) noexcept {
    constexpr std::int64_t kStoodForNs{1'000'000'000};
    if (speed_mps > kStationaryExecutionHoldSpeedToleranceMps) {
      moved_ns_ = now_ns;
    }
    return moved_ns_.has_value() && now_ns - *moved_ns_ < kStoodForNs;
  }

private:
  std::optional<std::int64_t> moved_ns_;
};

} // namespace drone_city_nav
