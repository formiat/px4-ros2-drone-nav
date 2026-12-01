#pragma once

#include "drone_city_nav/execution_plan_3d.hpp"
#include "drone_city_nav/types.hpp"

#include <cmath>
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
// The brake into the hold names no position (specification K98), so the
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

} // namespace drone_city_nav
