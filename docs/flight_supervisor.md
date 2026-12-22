# The Flight Supervisor

The safety of a flight in a process of its own (roadmap item 44). Written
before its code: what moves into the supervisor, what stays with the executor
and why, and how each property is checked. The interface a station commands
it through is [supervisor_interface.md](supervisor_interface.md); the ladder
it declares is specification K90 ([drone_control.md](drone_control.md)).

## Why

Everything that guards the vehicle ran inside the processes it guards. The
failsafe ladder lived in the offboard node, the operator's commands, the
batteries and the return in the mission monitor, and nothing watched the
offboard, the monitor or the obstacle memory at all. Measured on 2026-12-07,
one flight a cell, Urban on the lidar, a process killed or hung at the 30th
second of motion (the table is in roadmap item 44):

- **A silent obstacle memory is a crash** (r4927, r4928): the planner warns
  and flies on over the field it has, and a rotor met the staging area's base
  at 3 m/s 3.3 s later.
- **A crashed planner or monitor took the whole stack down** with the launch,
  the ladder with it; the autopilot then landed the vehicle by its own
  failsafe, where it stood, after up to 5 m flown unwatched.
- **A hung monitor was noticed by nobody**: the mission never ended, the
  operator's commands and the batteries' returns were gone, and the vehicle
  hung armed at its goal.

## What The Supervisor Is

One executable, `flight_supervisor`, in a package of its own, written in Rust
(roadmap item 56: the language was decided by the fault relays' rewrite). It
links none of the planner's, the memory's or the MPPI's libraries. It has
three sides:

- **The stack's side** (ROS 2): it hears each watched process, declares the
  ladder's rung on one topic, and passes commands to the stack on the
  operator's channel. Where the launch gives a safety area it also reads the
  autopilot's local position there (below).
- **The autopilot's side** (MAVLink on the onboard link, not through the
  stack's nodes and not through the uXRCE-DDS agent): it reads the
  autopilot's heartbeat (armed, the mode), its battery and its parameter
  `COM_DL_LOSS_T`. It sends the autopilot nothing but its own heartbeat and
  that one parameter request.
- **The station's side** (the same MAVLink link, forwarded by the autopilot):
  the commands in, the state out, the station's heartbeat.

## The Watched Processes

| Process | Its heartbeat, which exists already unless said | On the node clock every |
|---|---|---|
| The planner | `/drone_city_nav/mppi/planner_alive` | 250 ms |
| The offboard (the executor) | new: `/drone_city_nav/offboard_health`, the planner's pattern. The state it publishes already (`/drone_city_nav/vehicle_state`) follows the autopilot's local position and stops with the bridge, not with the node | 250 ms |
| The obstacle memory | `/drone_city_nav/obstacle_memory_status`, with every scan it takes in: a memory that takes nothing in is silent too, and is the same hazard | its scans (10 Hz and more) |
| The estimator | the position source's own odometry to the autopilot (`/fmu/in/vehicle_visual_odometry`): an estimator that hangs publishes none, and the lidar's publishes no pose it does not vouch for (K90) | its poses |
| The mission monitor | new: `/drone_city_nav/way_home_estimate_s`, the monitor's estimate of the way home (K11), which the supervisor's battery law needs | 250 ms |

A process is watched from the first time it is heard. Its silence is measured
on the node clock, the simulation's in every flight (K24); a heartbeat that
comes before that clock's first message is not counted. What the supervisor
could not hear is not silence: after a stall of its own longer than 250 ms
(its declaration period) every process is as lately heard as it was before
the stall, and its silence is measured on from there. In fifteen flights
without an injection (r4877 to r4886, r4917 to r4921) the planner's field was
never older than 1.0 s, so the memory's own pauses do not reach the law.

The mission monitor ends with its mission (K30), and is not watched after the
landing it reported with the vehicle disarmed (`MISSION_LANDED disarmed=true`
on the events' channel) until the next mission's readiness. Its process takes
longer than a second to go in one flight of eleven (65 of 735 kept flights, 6
to 8 s in the slowest), and that silence was read as a lost process at the end
of a healthy mission (r4973: rungs 1 and 2 declared over a landed and disarmed
vehicle). A monitor that falls silent in the air, or over a landing that ended
armed, is a lost process as before.

## The Ladder: Who Decides What

**One law, K90's own, with no new number.** A watched process heard once and
silent for 1.0 s is rung 1 (hover); silent for 5.0 s it is rung 2 (the landing
where the vehicle stands): the numbers K90 gave the lost planner, now also the
memory's, the monitor's and the offboard's. The estimator keeps the numbers
K90 gave it: silent for 0.5 s rung 1, which is the first moment of dead
reckoning, and three seconds of that, 3.5 s of silence, rung 3 (the landing
without an estimate). The declared rung is the highest any process asks, its cause that
process; it is left when the process is heard again, at any moment before the
ground (no latch, I3). The supervisor evaluates the law every 50 ms and
declares the result on `/drone_city_nav/flight_supervisor_state` (the rung,
its cause, the stamp) every 250 ms and at once on a change. That topic is also
the supervisor's own heartbeat. A change is one line of its log, with how long
the process had been silent: `FLIGHT_SUPERVISOR rung=N cause=NAME silent_s=S`.

The executor executes a declared rung whose cause is the planner, the memory,
the monitor or the safety area (below). One whose cause is the estimator it does not: rung 3 is its
own reflex by the same measurement (below), and the declaration is the
station's and the record's. One whose cause is the offboard nobody can
execute.

**What moved into the supervisor:**

| Decision | Was | Is |
|---|---|---|
| The landing for a planner lost for 5.0 s (K90, rung 2) | the offboard's own count | the supervisor's law; the offboard executes the declared rung |
| The obstacle memory silent | nobody's condition (a crash) | the supervisor's law: hover, then the landing |
| The mission monitor silent | nobody's condition (the vehicle hung at its goal for ever) | the supervisor's law |
| The estimator and the offboard silent | the estimator: the offboard's reflex alone; the offboard: nobody's | declared by the law, for the station and the record. The estimator's rung is executed by the reflex (below); a silent offboard can execute nothing, and the vehicle is the autopilot's by its own failsafe (below) |
| The main battery's return (K32) | the mission monitor's | the supervisor's: the autopilot's battery over MAVLink against the way home's estimate; it passes `home` to the stack |
| The station's commands | none came from a station (the evaluation pilot wrote to the operator's channel) | the supervisor's: the interface's commands in, the operator's channel out |
| The lost station | read from the autopilot's flag and reported, no reaction | the supervisor's law: `home` |

**What stays with the executor (the offboard node), and why:**

- **The brake of a horizon held past its promise** (K89) and **rung 1 by the
  executor's own measurements** (a horizon revoked or lapsed, the planner's
  heartbeat older than 1.0 s): they act inside the control tick, and a
  declaration from another process comes a period later at best.
- **Rung 3 whole** (the landing without an estimate): the position source is
  the executor's own input, its level hold begins with the first moment of
  dead reckoning (K19: 0.4 s before a wall in r1367), and the three seconds to
  the descent are counted by the same reading. A camera estimator that
  declares its dead reckoning is heard, not silent: its descent is the
  executor's alone and reaches the station as the mission's event (K26).
- **The pilot's priority** (K29): a mode the pilot chooses releases the stack
  in the tick it is read.
- **The execution of every rung**: the setpoints of the hold and of the
  landing are the offboard's, as the mission's landing is (K30).
- **The supervisor's own silence**, which only the executor can measure: the
  supervisor's state not heard for 1.0 s is rung 1, for 5.0 s rung 2, the same
  numbers again. A supervisor never heard is a silent one: the executor does
  not navigate without it, as it does not without the planner.

**What stays with the mission monitor:** the mission's own decisions (the
goal's substitution and the way home, K20; the carried light's battery and
its judgment, K11; the mission's landing, K30). They are the mission, not its
guard; a monitor that dies takes them with it, and the supervisor then lands
the vehicle.

**What the supervisor never does:** arm the vehicle, choose a mode, or send
the autopilot any command (K29; the owner's decision of 2026-12-07 on this
item). Where only a mode could help (the executor itself gone), the reaction
is the autopilot's own failsafe by its parameters (`COM_OF_LOSS_T`,
`COM_OBL_RC_ACT`: [px4_parameters.md](px4_parameters.md)); the supervisor
reports it to the station.

## The Safety Area

The ladder's last layer (specification K131; the owner's decision of
2026-12-18): a vehicle whose estimate ran away, or whose route left the
volume of its task, is stopped by something that does not ask the planner.
The autopilot's geofence cannot be that: PX4 evaluates it on a global
position only, and a flight without GNSS has none
([px4_parameters.md](px4_parameters.md)). The supervisor checks the area
itself and answers with the ladder's own rungs; the autopilot is not touched
and is given no global origin.

- **The area** is a box in the map's frame, its sides along the map's axes:
  six numbers the scenario gives at the launch (`SAFETY_AREA_BOUNDS_M`,
  `min_x,min_y,min_z,max_x,max_y,max_z`; the launch argument
  `safety_area_bounds_m`; the supervisor's parameters
  `safety_area_minimum_x_m` to `safety_area_maximum_z_m`). Without them there
  is no area and the supervisor behaves as before. The code knows no location
  (I5).
- **The position** is the one the autopilot flies by: its local position
  (`/fmu/out/vehicle_local_position_v1`, the samples it holds valid), brought
  into the map's frame by the transform the launch gives the stack and the
  supervisor alike (`px4_local_origin_*_m`, `px4_to_map_m**`). The
  simulator's truth is not the supervisor's to read.
- **The answer** is K90's rungs with K90's numbers: the vehicle outside the
  area is rung 1 (the hover) at once; outside for 5.0 s it is rung 2 (the
  landing where it stands). The cause is the area's own (`cause=area`, 6 in
  the state), and the line of the change carries how long the vehicle has
  been out: `FLIGHT_SUPERVISOR rung=N cause=area outside_s=S`. The arbitration
  is unchanged: the highest rung asked stands, and a watched process's on a
  tie.
- **The return.** The rung is left when the vehicle is inside again, as every
  cause's is, and it is inside again when it stands 0.10 m inside the
  boundary: the most the autopilot's estimate wandered about its own place
  while the vehicle stood (0.082 m over 38 stands of 27 Urban flights), so
  that a vehicle held at the boundary does not leave and return by the noise
  of its estimate.
- **A position that is not heard** declares no area: a position source that
  fell silent for 0.5 s is the ladder's own rung (the estimator's), and the
  count of the time outside goes on when the position is heard again.
- **What it is not.** The supervisor does not keep the vehicle inside: that
  is the planner's, by the envelope of its task. It answers when that failed,
  whatever the planner believes. It commands no mode and never arms (K29).
  It reads the autopilot's estimate and is as far off the truth as that is.

Flown on 2026-12-22 (`tools/injection_outcome.py`): an ordinary Urban flight
to the goal with a box that ends across the southern corridor before it
(`SAFETY_AREA_BOUNDS_M=-35,-35,0,36,50,20`), three flights a sensor set.

| Run | Set | Rung 1 after the planner's tick outside the box, s | Rung 2 after it, s | True speed at the exit, m/s | The brake ended beyond the boundary, m | The stack's stopping law for that speed, m | At rest, disarmed after the exit, s |
|---|---|---|---|---|---|---|---|
| r5687 | lidar | -0.06 | 4.97 | 4.26 | 3.29 | 3.52 | 9.2, 12.6 |
| r5688 | lidar | -0.05 | 4.97 | 4.04 | 2.77 | 3.25 | 9.1, 12.4 |
| r5689 | lidar | -0.05 | 4.95 | 4.64 | 3.14 | 4.01 | 10.9, 14.2 |
| r5690 | cameras | 0.01 | 5.00 | 1.47 | 0.65 | 0.82 | 9.1, 12.4 |
| r5691 | cameras | -0.01 | 4.99 | 1.88 | 0.28 | 1.11 | 9.4, 12.7 |
| r5692 | cameras | 0.01 | 4.98 | 1.91 | -0.21 | 1.15 | 10.0, 13.4 |

The supervisor hears the autopilot's position before the planner's next
tick, hence a rung declared before it; by its own count the rung stands 0.00
to 0.04 s after the first position outside, and on a replayed record 0.008 s
after the position's own crossing. The lidar set leaves the box accelerating
out of the corridor's entry, and its speed still rises for 0.2 s after the
declaration (the velocity loop's lag): the stopping law is the one the
stack's speed laws charge, the speed over 0.40 s of latency and its square
over twice the hold's 5.0 m/s^2; by the square alone the three stopped 1.0 to
1.5 m farther than 1.6 to 2.2 m. Every vehicle landed on the corridor's
floor and was disarmed by the autopilot's landing detector; no contact. In
r5692 the truth stood 1.07 m inside the boundary when the estimate left it.
Urban five and five with the box of the whole location
(`-35,-35,0,85,50,20`; r5693 to r5702): no rung of any cause, no check
failed, 1.430 m/s on the cameras and 2.346 on the lidar.

## The Launch

The supervisor is a node of the launch and of the onboard composition, with
its own executable; the simulation's build option
(`DRONE_CITY_NAV_ENABLE_SIMULATION`) does not remove it. Two rules of the
launch go, because they made a crash of one process the end of all:

- the planner's exit no longer shuts the launch down ("planner liveness is
  required"): the offboard and the supervisor outlive it and land the vehicle;
- the mission monitor's exit shuts the launch down only when the monitor
  ended by itself (the mission's result); a monitor that crashed does not.

The fleet's launch starts a supervisor for each vehicle on that vehicle's
onboard link (UDP 14540 and up, the autopilot's system id). Its supervisors
declare on one topic, as its planners share one heartbeat: a vehicle's own
silence there is the fleet's work (roadmap items 15 and 48).

## The Battery And The Station

- **The main battery** (K32, unchanged in what it decides): when the time the
  battery has left falls under 1.1 times the way home's estimate, the
  supervisor passes `home main_battery` to the stack, and says it again
  every second until the mission's own event says the vehicle is on its way
  home (a mission holds a return it has no position for); a new goal of the
  operator's begins the weighing again. The time left is the autopilot's own
  estimate where it has one, else the charge left over the rate it fell over
  the last 30 s, none while it does not fall; the reading is the autopilot's
  `BATTERY_STATUS` over MAVLink, which carries the charge in whole percents,
  so the rate is taken between the moments the reading changed. The way
  home's estimate is the monitor's (its heartbeat).
- **The station lost**: [supervisor_interface.md](supervisor_interface.md),
  "The Station Lost". The command is `home station_lost`.

The operator's `home` takes an optional word naming who turned the vehicle
(`main_battery`, `station_lost`; none: the operator), which the mission's
event carries as before.

## The Eight Properties And Their Checks

| Property | How it is checked |
|---|---|
| 1. A process of its own, started and stopped apart from the stack's nodes; no library of the planner, the memory or the MPPI | the package's manifest (its dependencies are the message packages and two crates); the script test starts the executable alone, sees it declare its state and end on a signal |
| 2. It reads the autopilot itself, the five heartbeats and the station | unit tests of the MAVLink readings; the injections "the agent killed" and "hung" (the supervisor goes on reporting the autopilot to the station while the stack's bridge is dead) |
| 3. It declares the rung and its cause on one topic; the executor executes it; the reflexes stay | the unit test of the decision table (heartbeats in, rung and cause out); the replays of the two regression bags (no rung through the whole replay; with the heartbeats' player stopped, rung 1 at 1.0 s and rung 2 at 5.0 s within one period); the injections "the planner", "the memory", "the monitor" killed and hung |
| 4. Its own silence is rung 1 after 1.0 s and rung 2 after 5.0 s at the executor | the offboard's unit test; the injections "the supervisor killed" and "hung" |
| 5. It takes the interface's commands and passes them on one channel; the battery and the lost station are its decisions | unit tests of the commands' reading and of both laws; a flight with three commands from a scripted station on each sensor set; a flight on a draining battery |
| 6. The lost station: heard once and silent past `COM_DL_LOSS_T`, `home`; never heard, nothing | the unit test; the injection "the station heard and killed in flight"; the Urban acceptance flown without a station |
| 7. No arming, no mode; every decision entered and left by measurement | the code sends the autopilot a heartbeat and a parameter request and has no other sender (the unit test of what it writes to the link); the decision table's test leaves each rung when the process is heard again |
| 8. One binary in the simulation and on board, nothing for tests only | the onboard image builds it on amd64 and arm64 with the simulation's option off; the flights run the binary the build installs |

## Dependencies

| Crate | Version | Licence, read in | For |
|---|---|---|---|
| `rclrs` | 0.8 (the derived image's, as the fault relays) | Apache-2.0 | the ROS 2 side |
| `ros-env` | 0.3 (as the fault relays) | Apache-2.0 | the message crates of the workspace and of the image |
| `libc` | 0.2 (0.2.191, already in the tree of `rclrs`) | MIT or Apache-2.0 (`Cargo.toml`) | the handler of SIGINT and SIGTERM: `rclrs` has none, and a launch started from a shell's background job hands its processes SIGINT ignored (the replay of r2918 ended the supervisor by SIGTERM five seconds late) |
| `mavlink` | 0.21.0, features `std`, `dialect-common`, `mav2-message-extensions` (the battery's time left, the text's chunks and the acknowledgement's target are extension fields); the socket is the standard library's | MIT or Apache-2.0 (`Cargo.toml`, `LICENSE-MIT`, `LICENSE-APACHE` of mavlink/rust-mavlink) | the autopilot's and the station's side |

Every crate `mavlink` brings with it is under MIT, Apache-2.0, ISC or the
Unlicense, or a choice among them (`cargo tree --format "{p} {l}"`); the
versions are `flight_supervisor/Cargo.lock`.
