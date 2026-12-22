# The Supervisor's Interface

What a ground station says to the flight supervisor and what it hears from it
(roadmap item 59, stage 0; the supervisor is
[flight_supervisor.md](flight_supervisor.md)). The station commands the
supervisor and never the planner. QGroundControl stays the pilot's station:
the arming, the mode and the autopilot's parameters go to the autopilot, not
through this interface, and nothing here can arm the vehicle or choose its
mode (specification K29).

## The Transport: MAVLink 2 Through The Autopilot

The commands and the state are standard messages of MAVLink's common set, so
that they pass where a telemetry radio passes. No dialect is defined and no
message of this project's own exists.

- **The station** is a MAVLink system of its own (255 by convention) on the
  autopilot's station link: in the simulator PX4's UDP port 18570, the station
  on 14550; on a vehicle the telemetry radio.
- **The supervisor** is a component of the vehicle's system: the autopilot's
  system id (1 for the first vehicle), component `MAV_COMP_ID_ONBOARD_COMPUTER`
  (191), on the autopilot's onboard link: in the simulator PX4's UDP port
  14580, the supervisor on 14540; on a vehicle the companion's serial or
  Ethernet link (`TELEM2`).
- **The autopilot forwards** between the two links. A message addressed to a
  component is passed to the link on which that component's heartbeat was
  heard; a message without a target is passed to every other link.

The choice was made by the rule the stage was given: MAVLink, if every command
and every field of the state is a standard message and PX4 v1.17 passes them
between the two links; ROS 2 messages otherwise. Both were checked:

- **In operation** (2026-12-07, r4932, PX4 v1.17.0 SITL with what its startup
  sets; no parameter changed): `mavlink status` in the running autopilot
  reads "Forwarding: On" on the station link (mode Normal) and on the onboard
  link (mode Onboard); a component 1/191 on the onboard link received the
  station's `HEARTBEAT` and its `COMMAND_LONG`, `COMMAND_INT` and `TUNNEL`
  addressed to it; the station received the component's `HEARTBEAT`,
  `COMMAND_ACK`, `STATUSTEXT` and `NAMED_VALUE_INT`; the autopilot answered
  `PARAM_REQUEST_READ` on the onboard link.
- **By the definitions**: every command below is a `MAV_CMD` of the common
  set. Three have no command of their own there (the survey's volume, the
  patrol, the inspection) and use the set's user-defined commands
  (`MAV_CMD_WAYPOINT_USER_n`, `MAV_CMD_SPATIAL_USER_n`, `MAV_CMD_USER_n`),
  which exist for that and need no dialect. `TUNNEL` is not used: its payload
  types over 32767 "should not be checked in to any widely distributed
  codebase", and a registered type is the MAVLink project's to grant.

On a vehicle the same forwarding is a parameter of the autopilot
(`MAV_n_FORWARD` of the two links, [px4_parameters.md](px4_parameters.md));
in the simulator PX4's startup starts both links with it.

## The Frame

Every position on the link is in the autopilot's local frame,
`MAV_FRAME_LOCAL_NED`: metres north, east and down of the autopilot's local
origin. It is the frame in which the autopilot itself reports the vehicle on
the same link (`LOCAL_POSITION_NED`), so a station needs no other. The
supervisor turns a position into the stack's map frame with the transform the
stack flies by (the launch's `px4_local_origin_*_m` and `px4_to_map_m*`). The
map's own frame is not sent: in some worlds it is a reflection of the
simulator's, and no `MAV_FRAME` names it. In a `COMMAND_INT` of a local frame
`x` and `y` are metres times 10 000 and `z` is metres.

## The Commands

Each is a `COMMAND_INT` or a `COMMAND_LONG` with `target_system` the
vehicle's and `target_component` 191. The supervisor answers every one with a
`COMMAND_ACK` to its sender and passes an accepted one to the stack on the
operator's channel (`/drone_city_nav/operator_command`, specification K31).
That channel and the events' (`/drone_city_nav/mission_events`, K26) are
reliable and transient local at every subscriber: a publisher that offers
less is refused by them and is heard by nobody (found in flight, r4955), so
every publisher of either offers the same, and a test holds each to it.

| Command | Message | Fields | Passed to the stack as |
|---|---|---|---|
| A new goal | `COMMAND_INT`, `MAV_CMD_DO_REPOSITION` (192), frame `MAV_FRAME_LOCAL_NED` | `x`, `y`: north and east, m x 10 000; `z`: down, m. `param1` to `param4` are not read (the speed and the heading are the stack's) | `goal X Y Z`, in the map frame |
| Stop | `COMMAND_LONG`, `MAV_CMD_DO_PAUSE_CONTINUE` (193) | `param1` 0 (hold). 1 (continue) is refused: the next command says where to | `stop` |
| Land | `COMMAND_LONG`, `MAV_CMD_NAV_LAND` (21) | none read: the landing is where the vehicle stands | `land` |
| Home | `COMMAND_LONG`, `MAV_CMD_NAV_RETURN_TO_LAUNCH` (20) | none | `home` |
| The survey's volume | `COMMAND_INT`, `MAV_CMD_SPATIAL_USER_1` (31005), frame `MAV_FRAME_LOCAL_NED` | `x`, `y`, `z`: the box's centre; `param1`, `param2`, `param3`: its half-extents north, east and down, m | `survey XMIN YMIN ZMIN XMAX YMAX ZMAX`, in the map frame |
| The patrol's waypoint | `COMMAND_INT`, `MAV_CMD_WAYPOINT_USER_1` (31000), frame `MAV_FRAME_LOCAL_NED` | `x`, `y`, `z`: the waypoint; `param1`: its index from 0; `param2`: the route's number of waypoints | kept by the supervisor until the route is whole |
| The patrol | `COMMAND_LONG`, `MAV_CMD_USER_1` (31010) | `param1`: laps (0: until told otherwise); `param2`: the period between laps' starts, s of the vehicle's clock (0: at once); `param3`: the route's number of waypoints, which must all have arrived | `patrol LAPS PERIOD X Y Z ...`, in the map frame |
| The inspection's face | `COMMAND_LONG`, `MAV_CMD_USER_2` (31011) | `param1`, `param2`, `param3`: the normal of the face meant, north, east and down, of any length above zero | kept by the supervisor for the inspection that follows |
| The inspection | `COMMAND_INT`, `MAV_CMD_SPATIAL_USER_2` (31006), frame `MAV_FRAME_LOCAL_NED` | `x`, `y`, `z`: the centre of the object's box; `param1`, `param2`, `param3`: its half-extents north, east and down, m; `param4`: the distance from the surface, m | `inspect XMIN YMIN ZMIN XMAX YMAX ZMAX DISTANCE [NX NY NZ]`, in the map frame: the normal where a face was sent before it |

The patrol is the mission monitor's (roadmap item 47): it flies the route's
points one goal at a time, as the operator's goals, lap after lap, a lap's
start held where the last point was reached until its period is over, and
lands after the last lap (K30); any other command ends it, and a return for
the battery or the light turns it home as any mission. The station sends the
route's waypoints first, each acknowledged when kept (a waypoint of a route of
another length begins a new route), then the patrol. The stack's side of
`survey` and `inspect` is the missions' (roadmap items 34 and 47). An
inspection looks at every face of its object unless the station names one
(specification F27): the inspection's command has no field left, so the
face's normal is a command of its own, sent first and acknowledged when kept,
as a patrol's waypoints are; the inspection that follows takes it with it,
turned into the map frame and of unit length, and the one after that looks at
every face again. The
inspection is the survey node's mode (launched with
`enable_inspection_mission`): the monitor takes `inspect` as the start of a
survey's kind of mission (its goals held when reached, its return home its
end) and holds the vehicle; the node surveys the box grown by the distance
(from that volume's nearest point, when the survey finds nothing to fly to
from where the vehicle is), then flies the viewpoints of the object's
measured surface, planned again after each, every one by an approach along
its normal so that the gaze faces it, logs a frame
(`INSPECTION_FRAME`, the pose and the time) at each, and sends the vehicle
home; another command of the operator ends it. The survey's volume is not
taken in flight: the supervisor answers it `MAV_RESULT_UNSUPPORTED`.

**Who may send.** Any system whose command reaches the supervisor addressed to
it. The link is the trust boundary, as it is for the autopilot (MAVLink 2
signing is the autopilot's setting and is not used in the simulator).

**What is never accepted.** Anything else, answered
`MAV_RESULT_UNSUPPORTED`: among it every arming and every mode
(`MAV_CMD_COMPONENT_ARM_DISARM`, `MAV_CMD_DO_SET_MODE`, a takeoff). A command
number the common set does not have is not a message the supervisor can read
and gets no answer. The
supervisor sends the autopilot no command at all; a station that wants the
autopilot's own Land or Return addresses the autopilot, as a pilot does.

**The answer.** `MAV_RESULT_ACCEPTED`: understood and passed to the stack (a
patrol's waypoint: kept for its patrol).
`MAV_RESULT_DENIED`: a field is not finite, the frame is not
`MAV_FRAME_LOCAL_NED`, or the patrol's route is not whole.
`MAV_RESULT_UNSUPPORTED`: as above. Whether the mission then took the command
is the mission's event (`OPERATOR_COMMAND ...`, below): a mission that has
ended takes none.

**A command lost.** The station hears no `COMMAND_ACK` and sends the command
again with `confirmation` one higher, as MAVLink's command protocol has it.
**A command repeated.** A `COMMAND_LONG` with `confirmation` above nought that
is a copy of the command last passed on from the same sender is acknowledged
again and not passed on a second time; a new command with `confirmation`
nought is always passed on. `stop`, `land` and `home` mean the same said
twice. A `COMMAND_INT` has no `confirmation`: a `goal` sent again is passed
on again and begins its one-waypoint mission again. **The answer lost.** The station repeats the
command; see above.

## The State

Most of the state is the autopilot's own stream on the station link, which a
station reads as from any PX4 vehicle; the supervisor adds what only the stack
knows.

| What | Message, from | Fields | Rate |
|---|---|---|---|
| The estimate | `LOCAL_POSITION_NED`, the autopilot (1/1) | `x`, `y`, `z` m and `vx`, `vy`, `vz` m/s in the autopilot's local frame: on the stack's own estimate, which the autopilot fuses (no GNSS) | 50 Hz in the simulator (PX4's startup); 1 Hz by PX4's normal mode on a vehicle, unless raised |
| Its uncertainty | `ESTIMATOR_STATUS`, the autopilot | `pos_horiz_accuracy`, `pos_vert_accuracy`, m | 0.5 Hz |
| The battery | `BATTERY_STATUS` and `SYS_STATUS`, the autopilot | `battery_remaining` %, `time_remaining` s (0: not estimated), `voltage_battery` mV | 0.5 Hz and 1 Hz |
| The autopilot's mode | `HEARTBEAT`, the autopilot | `base_mode` (armed: bit 7), `custom_mode` (PX4's main and sub mode), `system_status` | 1 Hz |
| On the ground or in the air | `EXTENDED_SYS_STATE`, the autopilot | `landed_state` | 1 Hz |
| The supervisor is alive, and how grave its state is | `HEARTBEAT`, the supervisor (1/191) | `type` `MAV_TYPE_ONBOARD_CONTROLLER`, `autopilot` `MAV_AUTOPILOT_INVALID`; `system_status`: `MAV_STATE_ACTIVE` no rung, `MAV_STATE_CRITICAL` rung 1, `MAV_STATE_EMERGENCY` rungs 2 and 3, `MAV_STATE_STANDBY` no rung and the vehicle disarmed | 1 Hz |
| The ladder's rung | `NAMED_VALUE_INT` `rung`, the supervisor | 0 none, 1 hover, 2 the landing where it stands, 3 the landing without an estimate (specification K90; its fourth rung, motors off, is the autopilot's disarm and is read in its heartbeat) | 1 Hz and at once on a change |
| The rung's cause | `NAMED_VALUE_INT` `cause`, the supervisor | 0 none; the process that is silent: 1 the planner, 2 the offboard, 3 the obstacle memory, 4 the estimator, 5 the mission monitor; 6 the safety area the vehicle is outside (specification K131) | with `rung` |
| The rung in words, and the supervisor's own commands | `STATUSTEXT`, the supervisor | `FLIGHT_SUPERVISOR rung=N cause=NAME silent_s=S` (how long that process had been silent; `rung=0 cause=none` when the rung is left); `FLIGHT_SUPERVISOR rung=N cause=area outside_s=S` (how long the vehicle has been outside its safety area); `FLIGHT_SUPERVISOR command=home cause=station_lost` (or `main_battery`) | on a change |
| The mission's events (specification K26) | `STATUSTEXT`, the supervisor | the event's line as the stack publishes it on `/drone_city_nav/mission_events`; over 50 characters it is sent in chunks (`id`, `chunk_seq`), as MAVLink 2 has it. `severity`: `MAV_SEVERITY_INFO`; `MAV_SEVERITY_CRITICAL` for a destruction and for a rung | as they happen |

**A message lost.** The periodic ones are replaced by the next; nothing is
asked again. A lost `STATUSTEXT` is not repeated: the rung and its cause are
also in the periodic values, a mission event is not (what a link that loses
packets does to them is stage 4 of roadmap item 59). **The station's own
heartbeat** (`HEARTBEAT`, `type` `MAV_TYPE_GCS`, 1 Hz) is what the supervisor
reads the station's presence by.

## The Station Lost

A station whose heartbeat was heard once and has been silent for longer than
the autopilot's `COM_DL_LOSS_T` (read from the autopilot over the onboard
link; 10 s by PX4's default) is lost: the supervisor passes `home` to the
stack, says so (`STATUSTEXT`), and passes it again every second until the
mission's own event says the vehicle is on its way home. A station never heard is nothing: a
flight without one flies as before. A station heard again after a loss
changes nothing by itself; its next command does. The autopilot's own
reaction to the same loss is the autopilot's, by `NAV_DLL_ACT`
([px4_parameters.md](px4_parameters.md)).
