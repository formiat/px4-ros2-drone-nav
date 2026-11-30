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
// A pin taken while the vehicle moves goes with it until it first rests
// (`carry`, `rest`): the brake into the hold names no horizontal position
// (specification K98), and the place to hold is where the brake ends. Left
// where the hold began, the pin lay a stopping distance behind the resting
// vehicle: twenty metres after a brake from 11.5 m/s, where the position hold
// and the brake then took the vehicle in turns for four and a half seconds,
// four metres a second squared either way (r4436).
class LocalHoldPin final {
public:
  // Takes the hold at `position`, keeping a pin the vehicle still stands on
  // and replacing one it has left. True when the pin is new.
  bool acquire(const Point3& position) noexcept {
    if (pin_.has_value() && !lease_active_ &&
        std::hypot(position.x - pin_->x, position.y - pin_->y, position.z - pin_->z) >
            kStationaryExecutionHoldPositionToleranceM) {
      pin_.reset();
    }
    lease_active_ = true;
    if (pin_.has_value()) {
      return false;
    }
    pin_ = position;
    rested_ = false;
    return true;
  }

  // The vehicle still brakes into the hold: a pin it has not yet rested on
  // goes with it. The height stays the one the hold was taken at.
  void carry(const Point2 position) noexcept {
    if (pin_.has_value() && !rested_) {
      pin_->x = position.x;
      pin_->y = position.y;
    }
  }

  // The vehicle rests in the hold: from here the pin stays, and an excursion
  // from it is drawn back, not followed.
  void rest() noexcept {
    rested_ = true;
  }

  // The hold is no longer the setpoint in force -- a horizon took the vehicle
  // over. The pin is kept for the next acquire to judge.
  void release() noexcept {
    lease_active_ = false;
  }

  void reset() noexcept {
    pin_.reset();
    lease_active_ = false;
    rested_ = false;
  }

  [[nodiscard]] const std::optional<Point3>& pin() const noexcept {
    return pin_;
  }

private:
  std::optional<Point3> pin_;
  bool lease_active_{false};
  bool rested_{false};
};

} // namespace drone_city_nav
