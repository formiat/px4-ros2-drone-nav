# PX4 Parameter Sets

The stack flies PX4 in offboard mode; which PX4 parameters it needs differs
between the simulation and a real vehicle (roadmap item 27 block 1,
specification K34).

| Set | Where | For |
| --- | --- | --- |
| Simulation | `scripts/px4_parameter_runtime.sh`: the estimator's sources, the battery and the vehicle's hover thrust exported as `PX4_PARAM_*` before PX4 starts, the speed profile typed into its console | every flight in Gazebo |
| Real vehicle | `drone_city_nav/config/px4/real_vehicle.params` (QGroundControl's format) | a vehicle with this stack on its companion computer |

## What the outcomes of a lost process stand on

Read from the running autopilot of a flight (r4922, 2026-12-07; `param show` in the simulated autopilot's
shell): `COM_OF_LOSS_T` 1.0 s, `COM_OBL_RC_ACT` 0, `COM_DL_LOSS_T` 10 s, `NAV_DLL_ACT` 0, `NAV_RCL_ACT` 2,
`COM_RC_IN_MODE` 1, `COM_RCL_EXCEPT` 0, `COM_DISARM_LAND` 2.0 s, `COM_LOW_BAT_ACT` 3.

- **The offboard's setpoints stop** (the offboard killed or hung): after `COM_OF_LOSS_T` the autopilot's
  offboard-loss failsafe. `COM_OBL_RC_ACT` 0 asks for Position mode, which needs a pilot's sticks; the
  simulation has none, and the failsafe ends in the landing mode: flown, 1.06 to 1.09 s after the process was
  lost, the vehicle on the ground at 0.69 to 0.70 m/s where it stood (r4941, r4943, r4960). The flight
  supervisor declares the rung and commands no mode (specification K29, K104).
- **The uXRCE-DDS agent is lost**: the autopilot hears neither setpoints nor the stack's odometry, and lands
  blind (r4950, r4951).
- **The station is lost**: `NAV_DLL_ACT` 0, the autopilot does nothing; the flight supervisor turns the
  mission home after `COM_DL_LOSS_T` of a station heard once (r4957, r4962).
- **The disarm** after any of these landings is the autopilot's land detector's, `COM_DISARM_LAND` after the
  touch.

On a real vehicle with a radio the first of these ends where `COM_OBL_RC_ACT` says; the register
([technical_debt.md](technical_debt.md)) names the choice that is open.

## What differs and why

| Parameter | Simulation | Real vehicle | Why |
| --- | --- | --- | --- |
| `CBRK_SUPPLY_CHK` | 894281 (check off) | 0 (check on) | the simulated vehicle has no power module to check |
| `COM_RC_IN_MODE` | 1 (joystick only) | 0 (radio) | the simulation has no radio; its evaluation pilot (`scripts/sim_pilot.py`) sends PX4 the commands a radio or a ground station would |
| `NAV_RCL_ACT`, `NAV_DLL_ACT` | PX4's defaults (the simulation sets `NAV_DLL_ACT 0`, as the default) | PX4's defaults | the stack never overrides the autopilot's own reaction to a lost link: it sees it, reports it and lets PX4 act (K29) |
| `MIS_TAKEOFF_ALT` | PX4's default, 2.5 m | PX4's default | through the stack's own mode (specification K91) the pilot takes off in PX4's Takeoff to this height and enters the mode two seconds after it is within 0.2 m of it; the stack's own takeoff climbs 2 m in offboard |
| `COM_OF_LOSS_T` | scaled with the simulation's speed factor by PX4's own startup | 1.0 s | PX4's default |
| `COM_OBL_RC_ACT` | PX4's default, 0 (Position mode) | PX4's default | what the autopilot does when the offboard's setpoints stop for `COM_OF_LOSS_T`; the stack's own ladder acts first wherever the offboard lives (K90, K104), and where it does not the autopilot's reaction is the vehicle's only one (below) |
| `COM_DL_LOSS_T` | PX4's default, 10 s | PX4's default | the flight supervisor reads it from the autopilot and turns the mission home when a station heard once is silent for longer (K104); the autopilot's own reaction to the same loss stays `NAV_DLL_ACT`'s |
| Geofence `GF_*` | off | on, as an example the size of the location, holding at the fence | PX4 evaluates the fence on a global position: in a GNSS-denied flight it is not evaluated, and the mission's own flight envelope bounds the flight. The area a flight without GNSS is held to is the flight supervisor's (specification K131, [flight_supervisor.md](flight_supervisor.md), "The Safety Area"): a box in the map's frame read against the autopilot's local position, answered by the failsafe ladder; no `GF_*` parameter is set for it and the autopilot is given no global origin |
| `SIM_BAT_*` | the simulated battery full (`SIM_BAT_MIN_PCT 100`), or drained over `MAIN_BATTERY_DRAIN_S` | none | PX4's battery simulator reports neither current nor time left and drained to its 50 % floor in a minute; the mission's return on the main battery (K32) is flown with it drained on purpose |
| `BAT1_*`, `BAT_*_THR`, `COM_LOW_BAT_ACT` | PX4's defaults | the battery's cells and capacity, PX4's thresholds and its return/land action | with a capacity PX4 estimates the time left the mission weighs against the way home |
| `EKF2_*` | the localization profile's (`LOCALIZATION_PROFILE`) | the same sources: external odometry, no GNSS, no magnetometer | the estimators of the stack are the vehicle's position source |
| `COM_DISARM_LAND` | PX4's default, 2 s | 2 s | every mission ends with a landing and this disarm (K30) |
| `MPC_THR_HOVER` | the vehicle's: 0.78 with the lidar on it, 0.72 without | the vehicle's own, measured in a hover (PX4's estimate, `hover_thrust_estimate`) | the position controller flies on it until its estimator's value turns valid, two seconds into the flight, and keeps the thrust of that moment by its integrator: a value that is not the vehicle's (the simulated airframe's default is 0.60) leaves the integrator charged through the first seconds of the plan (specification K106, r4984) |

## The pilot and the stack

The stack never arms the vehicle and never switches its mode (K29): the pilot
does, with the radio or a ground station, and in the simulation the
evaluation pilot does with the same PX4 commands. The stack flies the vehicle
while it is armed in offboard; a mode the pilot chooses, or the autopilot's
own failsafe, wins and is never undone by the stack.
