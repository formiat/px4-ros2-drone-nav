#pragma once

#include "drone_city_nav/types.hpp"

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>

#include <cstdint>
#include <limits>

namespace drone_city_nav {

inline constexpr float kPx4ForceDisarmMagicParam2{21196.0F};

enum class OffboardSetpointMode : std::uint8_t {
  kPositionHold,
  kTrajectoryPositionTracking,
  kVelocityCruise,
};

struct VehicleCommandEndpoint {
  std::uint8_t target_system{1U};
  std::uint8_t target_component{1U};
  std::uint8_t source_system{1U};
  std::uint16_t source_component{1U};
};

[[nodiscard]] const char* offboardSetpointModeName(OffboardSetpointMode mode) noexcept;

[[nodiscard]] const char* commandName(std::uint32_t command) noexcept;

[[nodiscard]] px4_msgs::msg::OffboardControlMode
buildOffboardControlMode(std::uint64_t timestamp_us, OffboardSetpointMode mode);

[[nodiscard]] px4_msgs::msg::TrajectorySetpoint buildPositionTrajectorySetpoint(
    std::uint64_t timestamp_us, Point2 local_target, double target_altitude_m,
    double yaw_rad,
    double vertical_velocity_up_mps = std::numeric_limits<double>::quiet_NaN());

[[nodiscard]] px4_msgs::msg::TrajectorySetpoint
buildVelocityTrajectorySetpoint(std::uint64_t timestamp_us, Point2 velocity_xy,
                                double vertical_velocity_ned_mps, double yaw_rad);

// The yaw rate by which a vehicle held in place turns to the heading its hold
// names (specification K87: the place of a body it has not looked at): the
// gaze's own law, a rate proportional to the remaining angle (1.5 a second),
// here inside 0.8 rad/s, the turn both estimators keep up with. Nought within
// 0.1 rad of the heading: the hold then keeps the heading the vehicle has, as
// a hold that names no other heading always does.
[[nodiscard]] double stationaryHoldYawRateRadps(double hold_yaw_rad,
                                                double heading_rad) noexcept;

// A position hold that turns: no yaw, the yaw rate alone (K17).
[[nodiscard]] px4_msgs::msg::TrajectorySetpoint
buildTurningPositionTrajectorySetpoint(std::uint64_t timestamp_us, Point2 local_target,
                                       double target_altitude_m, double yaw_rate_radps);

// The hold a vehicle is handed while nothing owns its motion and it still
// moves. A position setpoint alone brakes at whatever the position loop makes
// of a zero error: measured, a vehicle handed such a hold at 1.9 m/s took
// nine tenths of a metre to stop, half the deceleration the navigation stack
// plans its stopping distances against, and met the structure it had been
// stopped for. The hold therefore carries the braking as well: an
// acceleration opposing the vehicle's velocity, and the velocity that
// acceleration leaves one `braking_response_s` on. The acceleration is the one
// that brings the velocity to zero over `braking_response_s`, capped at
// `braking_acceleration_mps2`: full braking from speed, and a proportional one
// near rest. Full braking against a residual of a few tenths of a metre a
// second throws the vehicle the other way, and one recorded flight rang
// between the two for a second and a half at half a metre a second, never
// below the rest tolerance, and walked forty centimetres into the wall it had
// just stopped for.
//
// While it brakes the hold names no horizontal position, and its velocity is
// not nought (specification K98). Until 2026-11-30 it carried the pin and a
// zero velocity beside the acceleration: the autopilot's velocity loop added
// its own answer to a velocity error as large as the speed, asked ten metres a
// second squared and more where the airframe gives five or six, and its
// anti-windup turned the excess into a charge of the velocity integrator along
// the motion. A position hold lets such a charge carry the vehicle onward and
// unwinds it over seconds: r4399 stood 0.55 m short of the wall it had braked
// for and, under a hold that did not move, went 0.22 m further into it with
// half a metre a second squared still in the integrator. The velocity setpoint now runs
// ahead of the vehicle's own by the response time alone, the loop asks one and a half
// times the acceleration and no more, and what the brake leaves in the
// integrator points back along the way flown. The vertical axis is braked by
// its share of the same acceleration and holds no height either, and the
// vertical velocity asked for is the vehicle's own: the airframe hovers at
// 0.78 of its thrust, and the horizontal braking with the loop's answer (7.25
// m/s2) leaves half a metre a second squared for anything vertical. With the
// height pinned where the hold began, a vehicle revoked while it descended at
// 1.4 m/s had the autopilot ask 5 to 9 m/s2 upwards for the height it was
// leaving, the thrust stood at its limit for 0.7 s, the horizontal braking
// got 3.2 m/s2 of its 5, and the integrator took a charge along the motion
// after all: stopped 0.2 m short of a platform, the vehicle went on into it
// at 0.14 m/s (r4498; r4487 the same way; the thrust at its limit in twelve
// brakes of twenty-five in the finals world, every one of them in a descent).
// The height the setpoint carries is the vehicle's own, `altitude_m`, and it
// is there for the autopilot's choice of a velocity: with a vertical velocity
// asked and no height, PX4's position controller takes the derivative of the
// altitude for the vertical velocity, and the vehicle's own velocity asked of
// it is then an error as large as the two estimates differ, which the brake
// feeds back the next moment. With no satellite fix the derivative read 0.9
// m/s less than the velocity in a descent: revoked at 13.9 m/s and 1.4 m/s
// down, the vehicle was asked 3 m/s2 downwards from the brake's first moment,
// fell at 5 m/s by its estimate (the autopilot's limit) and 6.9 by the truth,
// and met the ground 32 m lower with the integrator charged downwards
// (r4689); r4688 came 3.9 m over the ground and climbed away the same way.
// A vehicle already at rest gets the plain position hold at `local_target`
// and `target_altitude_m`.
[[nodiscard]] px4_msgs::msg::TrajectorySetpoint buildBrakingHoldTrajectorySetpoint(
    std::uint64_t timestamp_us, Point2 local_target, double target_altitude_m,
    double altitude_m, Point2 local_velocity_xy, double vertical_velocity_up_mps,
    double braking_acceleration_mps2, double braking_response_s, double yaw_rad);

[[nodiscard]] px4_msgs::msg::TrajectorySetpoint
buildMppiTrajectorySetpoint(std::uint64_t timestamp_us, Point2 velocity_xy,
                            double vertical_velocity_up_mps, Point2 acceleration_xy,
                            double vertical_acceleration_up_mps2, double yaw_rad,
                            double yaw_rate_radps);

[[nodiscard]] px4_msgs::msg::TrajectorySetpoint buildMppiPathTrajectorySetpoint(
    std::uint64_t timestamp_us, Point2 local_position_xy, double altitude_m,
    Point2 velocity_xy, double vertical_velocity_up_mps, Point2 acceleration_xy,
    double vertical_acceleration_up_mps2, double yaw_rad, double yaw_rate_radps);

[[nodiscard]] px4_msgs::msg::VehicleCommand
buildVehicleCommand(std::uint64_t timestamp_us, std::uint32_t command, float param1,
                    float param2, const VehicleCommandEndpoint& endpoint);

} // namespace drone_city_nav
