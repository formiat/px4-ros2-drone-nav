# Scenarios

Everything this repository can fly or show, one command each, for someone who
has just cloned it and wants to know what there is to look at. Every command
runs from the repository root on a Linux host with Docker, git and the NVIDIA
container runtime, after one bootstrap:

```bash
./scripts/bootstrap.sh --no-run
```

That builds the dev image, PX4 SITL and the workspace and fetches the urban
environment; the first time it downloads several gigabytes and builds for
tens of minutes, and it is skipped thereafter. Stop any scenario, including
one that hung, with:

```bash
./scripts/stop_sim.sh
```

Run one scenario at a time. A second simulator beside the first competes for
the GPU and the real-time factor, and the flight it measures is not the
flight the stack would fly alone.

## The Flights

| Scenario | Command | What you see |
|---|---|---|
| **Urban point-to-point, GUI** — the default, and the demo video | `./scripts/sim_urban_point_to_point_gui.sh` | Gazebo and RViz side by side. One drone takes off from a pad in the DARPA SubT urban world and flies to a goal 400 to 630 m away through rooms, corridors, doorways and two shafts, with no map, no GNSS, no magnetometer and no lidar: a forward stereo pair and six small time-of-flight sensors. Since roadmap item 17 the location has no light of its own: the drone carries a light over the pair's field, steady in this flight (specification A10; its failures are scenarios of their own, and the moderate flicker of every flight until 2026-11-05 flies on `LIGHT_FAULTS=moderate`). In RViz the pink cloud is the obstacle memory it builds as it goes, the cyan fan the current stereo depth, orange the route it is committed to, the magenta sphere the goal. About five to six minutes of flight at 1.5 to 1.8 m/s. |
| **Urban point-to-point, headless** — the acceptance flight | `./scripts/sim_urban_point_to_point_headless.sh` | No windows. The same flight on the clear location, no smoke anywhere (specification F4, the owner's rule of 2026-10-24; from 2026-10-17 to 2026-10-24 it carried the location's smoke), the route volume the mission check asks the vehicle to cross and the memory snapshot the west hall's, ending in the mission check: no crash, the goal reached with the drone's **true** position inside 2.0 m of it, the mean speed, and every diagnostic ([`testing.md`](testing.md)). Everything lands in `log/runs/<run-id>/`, the manifest binding the commit, the configuration and the world by hash. |
| **Return home from a goal outside the location** — roadmap item 19's flight; **set aside** by the owner on 2026-10-08, neither flown nor recorded until item 19's proof is flown in item 18's blocking scenario (roadmap item 24) | `./scripts/sim_urban_return_home_headless.sh`, `./scripts/sim_urban_return_home_gui.sh`; on the lidar `./scripts/sim_urban_return_home_lidar_headless.sh`, `./scripts/sim_urban_return_home_lidar_gui.sh` | The acceptance flight with the goal placed behind the location's outer walls. The mission monitor floods the obstacle memory from the drone every 10 s; when the goal is given up (`GOAL_UNREACHABLE` in the log) it replaces the goal with the start, and the drone flies home back along the trail it flew out on and holds there as at any goal. On the stereo set the goal is given up by the light's battery (`trigger=battery`): the scenario carries 720 s of light, so the drone explores for two to three minutes and is home within five or six. On the lidar, which carries no light, the goal must be given up by the proof, and in this location the proof does not close ([`technical_debt.md`](technical_debt.md)): the lidar flight explores until its window ends. The check counts the return as the outcome asked for because the manifest records the injection, and it confirms from the location's truth grid (the voxelized collision world, [`environment_candidates.md`](environment_candidates.md)) that no way leads from the start to that goal. The truth grid is a local artifact the headless command checks for first. |
| **The same flight on the 3D lidar** | `./scripts/sim_urban_point_to_point_lidar_gui.sh`, `./scripts/sim_urban_point_to_point_lidar_headless.sh` | The lidar on the airframe, a full spherical scan in RViz, memory filling in every direction to about 35 m, and the flight at 2.4 to 2.7 m/s: the drone flies as fast as it can stop inside the range its sensor is guaranteed to have resolved, and the lidar resolves further than the cameras. Localization is a lidar-inertial estimator, still no GNSS. |
| **The carried light fails** — roadmap item 17 | `./scripts/sim_urban_light_failure_headless.sh`, `./scripts/sim_urban_light_failure_gui.sh` | The dark flight with the drone's light failing worse and worse: outages from the twentieth second of flight, growing to 4.5 s of dark every 8 s, never announced to the drone. It stops when it cannot see, judges its light unreliable from its frames (`GOAL_UNREACHABLE trigger=unreliable_light` in the log) and flies home, about a minute in. |
| **A low battery at launch** — roadmap item 17 | `./scripts/sim_urban_low_battery_headless.sh`, `./scripts/sim_urban_low_battery_gui.sh` | The dark flight with 240 s of light in the battery, too little to reach B. The drone flies towards B while its charge covers the way home with a margin (specification K11), turns when it no longer does (`trigger=battery`, some 70 s in) and returns. |
| **A long flight under failures** — roadmap item 17; **set aside** by the owner on 2026-10-08, neither flown nor recorded without the owner's word | `./scripts/sim_urban_long_failures_headless.sh`, `./scripts/sim_urban_long_failures_gui.sh` | B and back to the start, under the moderate flicker and the camera stream's failures: 0.2 to 1 s of frames lost, or frames handed over 0.1 to 0.5 s late for 1 to 3 s, every 5 to 30 s. It ends at the start either way: through B, or with B given up for a light judged unreliable (`GOAL_UNREACHABLE trigger=unreliable_light`). |
| **The light lost** — roadmap item 17 | `./scripts/sim_urban_light_lost_headless.sh`, `./scripts/sim_urban_light_lost_gui.sh` | A short flight to B in which the light is all but gone from the forty-fifth second: outages of a minute to the dark a second apart, the harshest the owner's range allows, with the stream failing too. The drone stops where it cannot see, holds on dead reckoning, judges its light unreliable, and after three seconds of dead reckoning descends level at 0.5 m/s onto whatever floor is below it. The check asks only that it stays whole. |
| **The clear location** — the reference without smoke | `./scripts/sim_urban_clear_headless.sh`, `./scripts/sim_urban_clear_gui.sh` | The ordinary flight under its reference name of 2026-10-17 to 2026-10-24, when the ordinary flight carried the location's smoke: since 2026-10-24 the two are the same flight (`SMOKE_ZONES=""`, F4, the owner's rule). |
| **The dense plumes alone** — roadmap item 18's measurement | `./scripts/sim_urban_smoke_headless.sh`, `./scripts/sim_urban_smoke_gui.sh` | **Not flown since 2026-10-24** (the owner's rule, F4: no smoke flight; the command stays as the record of the measurement). The ordinary flight with four plumes of white smoke (specification A13) beside the route where the location is wide, one on the route in the start hall to fly round, none closing the way: the start hall at (8,27) and (12,22), the tunnel's mouth at (18,-10), the east hall at (68,-20), 1/m. The pair sees nothing through them, the ring and the lidar return from them as fail evidence (K37, K38), the braking contract reads the collapse of its range, and the stereo set sees a plume's face as an obstacle (K44); the mission check fails a true position inside a plume (R7). |
| **Smoke closes the way** — roadmap items 18 and 24 | `./scripts/sim_urban_smoke_blocked_headless.sh`, `./scripts/sim_urban_smoke_blocked_gui.sh` | **Not flown since 2026-10-24** (the owner's rule, F4: no smoke flight; the command stays as the record of the measurement). One plume of 3/m fills the north corridor at (4,43), 4.4 m wide: no route to B exists. On the lidar the plume is in the memory from outside (K37) and item 19's proof gives the goal up (`trigger=topological`); on the stereo set the plume is the frame's largest lit silence that comes nearer and grows as the vehicle flies toward it (K44), its face marked in the memory from 1.5 to 2.5 m before it, the halo too, the corridor closes and the planner searches the location for another way; the stereo set cannot prove there is none (its lamp reaches 5 m, the proof's flood runs through the halls it has not seen), so, as the goal-outside flight does (A8), it launches with 720 s of light and comes home on its charge (K11, `trigger=battery`). The vehicle has no rung, hold or return of its own for smoke (the owner, 2026-10-18; K40 withdrawn) and never enters the plume in truth (R7). The way home is the way it came. |
| **The moderate rooms alone** — roadmap item 23's measurement | `./scripts/sim_urban_smoke_rooms_headless.sh`, `./scripts/sim_urban_smoke_rooms_gui.sh` | **Not flown since 2026-10-24** (the owner's rule, F4: no smoke flight; the command stays as the record of the measurement), **except as the cold control of roadmap item 32's acceptance (the owner, 2026-10-24: the hot smoke of item 32 is flown only for that acceptance, in its own scenarios)**. The ordinary flight with two rooms filled wall to wall with moderate smoke, 0.1/m (a visibility of about 30 m): the west hall at (-20,22.5), which the circuit's way to B crosses, and the tunnel's mouth at (18,-6), which the way passes by; the rest of the location clear (two rooms on the way carried the stereo set's estimator 6 to 7 m off by B, r1664). The vehicle flies through them: the braking contract ties its speed to the range the frame measures (K9), the lidar reads the walls through the smoke as its last return (A13), and the memory of the west hall is read against the truth after the flight (`tools/room_memory_truth.py`). The mean flight speed through them is the requirement under smoke. |
| **The hot plume** — roadmap item 32 | `./scripts/sim_urban_hot_smoke_plume_headless.sh`, `./scripts/sim_urban_hot_smoke_plume_gui.sh` | Flown only for item 32's acceptance (the owner, 2026-10-24: hot smoke joins no ordinary scenario). The location's plume at (12,22,11), which the ordinary route passes within a metre, 3 x 3 x 3 at 1/m, with a heat source at its centre (`HEAT_SOURCES`, a 0.3 m body at 500 K the smoke model's relay creates in the world); the smoke face (K44) is on. The thermal core (K39, K49) sees the source through the smoke; the vehicle keeps the standoff of 4 m from the range point it reads (the face's range, or the conservative 5.2 m), goes round and reaches B; the truth is judged never inside the plume (R7) and never within the standoff of the source (K49). |
| **The hot room** — roadmap item 32 | `./scripts/sim_urban_hot_smoke_room_headless.sh`, `./scripts/sim_urban_hot_smoke_room_gui.sh` | Flown only for item 32's acceptance (the owner, 2026-10-24). The moderate rooms of item 23 with a heat source on the route's crossing of the west hall (its middle, (-26.6,24.5,5)): a moderate room the vehicle crosses when cold (item 23) is not entered toward its source when hot; the way round it at the standoff or the way home by the proof of item 19 (`RETURN_HOME_ALLOWED`) are both the rule's, and the truth is judged never within the standoff. |
| **A walking body** — roadmap item 21 | `./scripts/sim_urban_walking_body_headless.sh`, `./scripts/sim_urban_walking_body_gui.sh`; `_oncoming_`, `_side_` the same | The urban flight with a warm body of a person's size walking back and forth across the corridor at x 40 at 1.2 m/s (`-oncoming` along the corridor toward the vehicle, `-side` out of a side room), tagged 307 K: the thermal core sights it (`HEAT_SOURCE class=body`, the overlay's WARM BODY), the memory holds it in its moving layer, follows it by the core's marks, keeps a place for it (a walk wide while its walk is not measured) and sweeps where it is going, and the planner slows toward it and goes over it at the level kept 0.75 m and its own clearance over the head, risen there before the body comes, or backs away. Accepted on 81a31584 (2026-11-17, roadmap item 21: the eighteen meetings of the three scenarios on both sets and five flights a set past the crossing body, no contact). A body that stands is `MOVING_BODIES` with a walk of no length (`tools/wall_by_body.py` reads the wall beside it). `tools/body_encounters.py` reads the meeting afterwards (specification F23, K65, K66). |
| **The large dark hall** — roadmap item 29 | `./scripts/sim_dark_hall_headless.sh`, `./scripts/sim_dark_hall_gui.sh` | A world of its own (`environments/fixtures/dark_hall`): a closed hall 80 x 60 m and 20 m high with no light, the pad 4 m from the west wall, the vehicle facing it as it stands, and the goal 64 m east at 6 m. At that height the carried light reaches the floor only at the bottom edge of the frame and nothing ahead: empty darkness, which a camera vehicle's frames cannot tell from a failed light. The ordinary flight's moderate flicker flies with it. Accepted on 2026-10-14 (r1488 to r1490, the videos in `log/videos/2026-10-14`). |
| **The dark void** — roadmap item 31 | `./scripts/sim_dark_void_headless.sh`, `./scripts/sim_dark_void_gui.sh` | The same hall, a climb straight up over the pad to 14 m (a first goal; the planner flies a route as the straight line, and a single goal at height was crossed as a ramp 2 to 10 m over a floor the light still reached, r2173), then the crossing at 14 m: the carried light reaches neither the floor 14 m below nor the ceiling 6 m above, the pair matches nothing and the tracker holds nothing (specification K46), and the vehicle flies on through the void it measured. The goal by the east wall, 4.5 m from it at 14 m (`dark_void_point_to_point_scenario.json`: a wall within the light's reach at the end, the goal within 2 m by the truth as always); `DARK_VOID_SCENARIO_PATH=drone_city_nav/config/dark_void_mid_point_to_point_scenario.json` puts it in the hall's middle, an arrival on dead reckoning alone, judged by the truth within the estimator's published uncertainty (two sigma) plus 2 m. |
| **The held-out worlds** — roadmap item 33 | `./scripts/sim_cave_point_to_point_headless.sh`, `./scripts/sim_cave_point_to_point_gui.sh`, `./scripts/sim_finals_point_to_point_headless.sh`, `./scripts/sim_finals_point_to_point_gui.sh`; on the lidar `./scripts/sim_cave_point_to_point_lidar_headless.sh`, `./scripts/sim_finals_point_to_point_lidar_headless.sh` and their `_gui` | The ordinary flight on a world the stack never flew, nothing adapted to it: Cave Circuit Practice 01 (caverns, shafts, elevation) and Finals Prize Round World 07 (tunnel, urban and cave geometry in one). The start and the goal are drawn from each world's truth grid by `tools/heldout_scenario.py` with a recorded seed (the scenario files carry the seed and the route's length along the grid, 300 to 600 m as the urban mission's: 362.6 m on the finals world, 389.5 m in the cave; the longest pair with a landing patch when the band holds none), inside the space the world's shells enclose, each start and goal proven inside by `tools/scenario_inside.py` (specification K63: the proof is in the scenario file, the flight's check measures it again), the start on a pad over a flat patch of floor, the goal 1.5 to 3 m over a floor under a ceiling with a landing patch under it. The flights of 2026-10-31 flew outside the worlds' shells (until 2026-11-05 the tool took the void round the tunnels for the world and the start and the goal stood on a tunnel's outside; roadmap item 33, reopened): the scenarios were drawn again inside the worlds and flown there on 2026-11-08 (twenty flights on 5b7b3380, roadmap item 33's record). The stack's obstacle memory is a box of fixed size at fixed map coordinates (`urban_mvp.yaml`): each held-out world's canonical file places that box over the world by one rule (the window holding the most of the world), so the flight is in the part of the world the box covers. No route volume, no snapshot bounds, no smoke zones: those are the urban targets' own. |
| **The open sky** — roadmap item 39, stages 0 to 2 and 5 | `./scripts/sim_open_sky_point_to_point_headless.sh`, `./scripts/sim_open_sky_point_to_point_gui.sh`; on the lidar `./scripts/sim_open_sky_point_to_point_lidar_headless.sh`, `./scripts/sim_open_sky_point_to_point_lidar_gui.sh` | The autopilot's baylands park (`environments/fixtures/open_sky_baylands`: a park by the water, trees, paths, a few buildings, 786 x 566 m) under its sun and sky, flown by the point-to-point mission 4 to 8 m over the ground through three goals drawn by `tools/open_sky_scenario.py` with a recorded seed (each 500 to 700 m from the previous along the grid, 6 m over the ground, over a landing patch; 1.6 km in all), the start on a pad at the edge of the memory's box. The world's spherical coordinates feed the vehicle's satellite sensor; the mission window is 2400 s. The stereo set flies it under the sun on the textured world with `LIGHT_FAULTS=none` (K12 reads the carried lamp, not the daylight); `LOCALIZATION_PROFILE=hybrid` adds the satellite fixes to the estimator through the simulation's fault relay, and `GNSS_FAULTS="variant@start:duration[:magnitude]; ..."` (lost, flap, jam, degraded, walk, jump, replay, bad_velocity, bad_time, return_offset; the times from the airborne moment, the seed the run's) plays the signal's failures the acceptance flies (F22). The full set (roadmap item 39 stage 5, R8) is the 3D lidar for the obstacles with the camera set mounted for the estimate: `NAVIGATION_SENSOR_PROFILE=lidar CAMERA_PROFILE=stereo_tof LOCALIZATION_PROFILE=hybrid REAL_TIME_FACTOR=0.8` on the headless target; it flies each leg over everything the memory holds (K76: some 25 m over the goals here), 13.5 to 14 m/s between its climbs and descents, the 1.6 km in 147 s (10.22 m/s mean, r3451 to r3455), and its mission check reads R8. The camera set alone keeps the route 4 to 8 m over the ground at 1.7 m/s. |
| **The survey** — roadmap item 34, specification F20; the mission itself, with its order and its result, is [`missions.md`](missions.md) | `./scripts/sim_urban_survey_headless.sh`, `./scripts/sim_urban_survey_gui.sh`; on the lidar `./scripts/sim_urban_survey_lidar_headless.sh`, `./scripts/sim_urban_survey_lidar_gui.sh` | No goal: the vehicle flies to the frontiers of its own memory inside the volume the scenario orders (`survey_volume_m`, the start's building and the west corridor), looks at each from a vantage, and comes home by its own track when none is left (`SURVEY_DONE`) or when the battery says so (K32). The mission check reads the coverage of the truth's flyable cells within the sensor's reach of the flown path from the memory's last snapshot, which is the volume. The mean speed is a figure, not a gate. The held-out worlds have their surveys too, nothing adapted: `./scripts/sim_finals_survey_headless.sh` and its GUI and lidar pairs (the finals' staging area and the way to the tunnels' entrance, 30 x 60 x 12 m round the point-to-point start) and `./scripts/sim_cave_survey_headless.sh` with its pairs (the cave's start cavern, 30 x 60 x 12 m round the point-to-point start, the long side along the route's first leg), each volume's start proven inside the world (K63). The urban survey's larger volumes are scenario files of their own (`urban_circuit_practice_01_survey_building_scenario.json`, the start building whole, 58 x 42.5 x 18 m; `..._survey_location_scenario.json`, the whole location, which the reading's flood budget does not hold), flown by `make sim-urban-survey-headless SURVEY_SCENARIO_PATH=... SURVEY_VOLUME_M=...`. The flight inside the surveyed volume, `./scripts/sim_urban_point_to_point_in_volume_headless.sh` (the goal at the west corridor's low end), takes a survey map by `STATIC_OCCUPANCY_3D_PATH` (roadmap item 11; refused by the route's certification today, the register) and flies without one otherwise. |
| **The camera flight with GNSS** | `./scripts/sim_urban_point_to_point_gnss_gui.sh`, `./scripts/sim_urban_point_to_point_gnss_headless.sh` | Nothing visible changes. GNSS only changes what the autopilot fuses as its position; it is the comparison baseline, and the records show it in the manifest and in the truth-at-goal figure. |
| **Cooperative traffic, GUI** | `./scripts/sim_cooperative_traffic_urban_gui.sh` | Four drones in the urban world exchanging flight intents and choosing complementary maneuvers to keep 5 m apart; a spectator camera follows one and moves on if it is lost. Flies the `gnss` profile. **Not flight-verified since the interception missions were removed** (roadmap item 15 waits for it), and this workstation holds two lidar vehicles at real time, not four: expect the simulation to run below real time. |
| **Cooperative traffic, headless** | `./scripts/sim_cooperative_traffic_urban_headless.sh` | The same with the cooperative referee's separation gates instead of windows. |
| **A flight by a survey's map** — roadmap item 11, specification K71 | `MEMORY_PRIOR_OCCUPANCY_3D_PATH=<map>/occupancy.occupancy3d ./scripts/sim_urban_point_to_point_in_volume_headless.sh` (without the variable: the same flight with an empty memory) | A flight to a goal inside the Urban survey's volume (the west corridor's low end) whose obstacle memory starts from a survey's map (`tools/survey_map.py`). The log says `OBSTACLE_MEMORY_PRIOR occupied_voxels=... laid_voxels=...`; what the flight sees confirms a cell of the map or frees it. |
| **A flight held to a safety area** — roadmap item 44, specification K131 | `SAFETY_AREA_BOUNDS_M=-35,-35,0,36,50,20 ALLOW_MISSION_FAILURE=true ./scripts/sim_urban_point_to_point_lidar_headless.sh` (or the camera set's script; with `-35,-35,0,85,50,20`, the whole location, the flight is the ordinary one) | The flight supervisor reads the autopilot's local position against the box. Where the box ends across the southern corridor before the goal the log says `FLIGHT_SUPERVISOR rung=1 cause=area outside_s=...` as the vehicle leaves, `rung=2` five seconds later, and the vehicle lands where it stopped and disarms; `tools/injection_outcome.py rN` reads the exit. |
| **A static-map flight** | `ENABLE_STATIC_MAP=true STATIC_OCCUPANCY_3D_PATH=<occupancy3d> ./scripts/sim_urban_point_to_point_gui.sh` | The planner's static mode, kept from before the obstacle memory; it certifies no route beside an observed world and flies nothing today (the register). A survey's map is flown by the row above. |

Every scenario is a named script, and inside `./scripts/dev_shell.sh` a
`make sim-*` target of the same name. Each named scenario sets only what makes
it that scenario and runs the point-to-point mission's own target, so the
flights differ in nothing but what their names say. The switches underneath
(`CAMERA_PROFILE`, `NAVIGATION_SENSOR_PROFILE`, `LOCALIZATION_PROFILE`,
`MISSION_GOALS_XYZ_M`, `SMOKE_DURATION_S`, and
`BLANK_PANELS="x,y,z,yaw,width,height;..."` (roadmap item 18 stage 0b's test object: across the route at `8,21,9.5,1.5708,3,2`, beside it at `8,23,9.5,0,3,2`; `tools/panel_memory.py` reads what the memory held of one), uniform matte
panels for roadmap item 17 stage 2) still work on any of them, for a
combination no name covers; the estimator is not named when GNSS is off,
because each sensor set has its own ([`localization.md`](localization.md)).

## The Worlds Alone

| Scenario | Command | What you see |
|---|---|---|
| **Environment demo** | `./scripts/sim_environment_demo.sh` (the urban world; another with `ENVIRONMENT_DEMO_ID=<id>`) | Only Gazebo, only the world: no PX4, no ROS, no drone, no mission. Fly the free camera through it with the mouse to see where the flights go. |

The IDs, from [`environment_candidates.md`](environment_candidates.md):
`urban_circuit_practice_01` (the one every flight uses),
`cave_circuit_practice_01`, `finals_prize_round_world_07`,
`tunnel_circuit_practice_01`, `cave_world`, `industrial_warehouse`,
`aws_robomaker_small_warehouse`. The first three are versioned release
artifacts and load without further steps; the rest are evaluation candidates
that need their source assets cached and say so if they are absent. The
urban world is the one every acceptance flies; the cave and the finals worlds
are flown by roadmap item 33's held-out scenarios above.

## The Pilot, The Operator And Injected Failures

Every flight ends landed and disarmed: after the goal, or after the way home,
the vehicle holds its position and descends until PX4 lands and disarms it
(specification K30). The stack never arms the vehicle and never switches its
mode (K29): in the simulation an evaluation pilot, `scripts/sim_pilot.py`,
does it with the commands a radio or a ground station sends PX4, once at the
start, and its record lands in `log/runs/<run-id>/pilot.csv`. These switches
work on any scenario above; they are evaluation knowledge the vehicle never
receives:

| Switch | What it does |
|---|---|
| `PILOT_EVENTS="ACTION@SECONDS;..."` | the pilot's actions on the autopilot's clock: `hold`, `posctl`, `land`, `kill` (the motors killed in flight), `rc_loss` (the radio falls silent); and the operator's commands on `/drone_city_nav/operator_command` (K31): `cmd:stop`, `cmd:land`, `cmd:home`, `cmd:goal:X,Y,Z`; a ground station's steps through the flight supervisor's interface ([`supervisor_interface.md`](supervisor_interface.md)): `station:on`, `station:off`, `station:stop`, `station:land`, `station:home`, `station:goal:N,E,D`, `station:patrol:LAPS:PERIOD:N,E,D:N,E,D...` and `station:inspect:N,E,D:HN,HE,HD:DIST[:NN,NE,ND]` (the tail names one face by its normal), north, east and down of the autopilot's origin (`scripts/sim_pilot.py`); and an injected failure of an onboard process by its executable's name: `fault:stop:NODE` (hung), `fault:resume:NODE`, `fault:kill:NODE` (crashed). Example: `PILOT_EVENTS="cmd:stop@80;cmd:goal:0.749,21.247,9.6@100"` |
| `SCENARIO_OBJECTS="xmin,ymin,zmin,xmax,ymax,zmax;..."` | boxes set down in the running world at the launch, each by its corners in the map frame (`scripts/scenario_objects.py`; specification F26): an object for the inspection in a world that holds none. Still, textured, with a collision; the world's file and its truth are not changed (`tools/truth_with_box.py` writes the copy the measures read, `tools/object_candidates.py` chooses the place). Example: `SCENARIO_OBJECTS="8.5,28,7.75,11.5,32,10.75"` |
| `LAUNCH_EXIT_WATCH_S=SECONDS` | after a launch that returned by itself (a killed planner takes the whole launch down) the simulator and the autopilot are kept that many seconds of simulation longer, so that the record shows what the autopilot does with a vehicle whose stack has gone. Unset: the run ends with the launch |
| `PILOT_RC=1` | a radio heard from the start (the pilot's sticks centred), so that `posctl` is possible and `rc_loss` is a loss |
| `MAIN_BATTERY_DRAIN_S=SECONDS` | PX4's simulated battery drains from full to 5 % over that time; the mission weighs it against the way home and returns (K32). Without it the battery stays full |
| `IMU_FAULTS=holes` | holes in the autopilot's IMU stream as the camera estimator receives it, 2 s at 60 s and 4 s at 120 s; the estimator starts again on the autopilot's pose after each (K28) |
| `LIGHT_ZONES="x,y,z,radius,falloff;..."` | the carried light out inside a radius and fading over the falloff around world points ([`camera_perception.md`](camera_perception.md)); `2,42.9,9.4,3,0.3` cuts it 0.2 m from a wall, the loss beside a wall |
| `SMOKE_ZONES="x,y,z,sx,sy,sz,sigma;..."` | boxes of white smoke in the world frame, sigma their extinction coefficient per metre (the visibility about 3/sigma m); the ordinary flight sets none (the clear location, F4, the owner's rule of 2026-10-24; no smoke flight is flown), the smoke scenarios set their own; read by every sensor through the smoke model and drawn in the world half of a recording, not in RViz (specification A13, K26, [`obstacle_mapping.md`](obstacle_mapping.md)); `SMOKE_SEED` the seed of their form. Not with `STREAM_FAULTS`, which relays the pair's images too |
| `SMOKE_FACE=true` | the stereo set's smoke face detector on (specification K44): the depth node lays a dense plume's face in the memory and bounds the motion before it. Off by default since 2026-10-24 (the owner's rule): the ordinary flight carries no smoke detection |

A GNSS-denied PX4 refuses `hold` (its Hold mode needs a global position);
the pilot's means there are `posctl` with a radio, `land` and `kill`.

## Reading A Flight Afterwards

A headless flight writes `log/runs/<run-id>/`: the manifest, the mission
check's verdict, the resource record, the estimator's health, the planner's
and controller's diagnostics and the true trajectory from the simulator. A
GUI flight writes the simulator's output to `log/gz_drone_nav.log` and its
window's to `log/gz_gui_drone_nav.log`, which is where to look if no window
appears ([`troubleshooting.md`](troubleshooting.md)). The GUI flight keeps
Gazebo and RViz open after the result so the world can be inspected.

## Recording A Flight With Nobody At The Desk

`./tools/record_flight.sh SCENARIO RUN DIRECTORY` flies one scenario on the
stereo set as its headless flight with the Gazebo window and RViz open, and
leaves two split videos in `DIRECTORY`: the 3D world on the left, RViz on
the right, one with the third-person view and one with the top-down view.
A video is the whole flight, from the windows standing to the flight's end,
at the flight's own pace, never cut and never shorter than a minute. `./tools/record_batch.sh DIRECTORY PASSES FIRST_RUN` flies
every scenario above on the stereo set round robin and writes `index.md` beside the videos.
Nobody moves a view, and nothing but the two pictures is in the frame. A
recorded flight is flown at a real-time factor of 0.6 (`REAL_TIME_FACTOR`),
which the reference workstation holds beside the windows; one the host's
verdict counts is a flight like any other
([`specification.md`](specification.md) A7, A11, K25;
[`roadmap.md`](roadmap.md) item 20). The world's half is as dark as the
location is, and flights on the lidar, which carries no light, are not
recorded.

`./tools/render_flight.sh SCENARIO RUN DIRECTORY` makes the same two files without slowing the flight: the scenario flies as its ordinary headless flight at real time with no window, recording what RViz shows, and the pictures are drawn afterwards, the world held paused with the vehicle moved through its true poses and its light as it was, RViz playing the record; the rotors stand still in the rendered world. It is how a flight is recorded since 2026-10-13 (specification A11).

Whenever RViz is open, the evaluation overlay ([`rviz.md`](rviz.md),
specification K26) writes over the vehicle what it has decided and draws its
estimate against the truth, so that each scenario reads without a word:

| Scenario | What the overlay shows |
|---|---|
| Ordinary dark flight | `TO GOAL` to `GOAL REACHED`; the light's bar stays full (it dips and recovers, and the speed with it, only under `LIGHT_FAULTS=moderate`); the two trails lie on each other |
| The carried light fails | the bar dips longer and longer, then `LIGHT UNRELIABLE -> HOME` in amber and the way back along the trail |
| The light lost | both bars fall to zero (`SEES` to 4 %), `DEAD RECKONING` in red, `LEVEL DESCENT`, `LANDED`; the white estimate and the green truth part by the drift of the reckoning, and the vehicle is down before the drift reaches a wall |
| A low battery at launch | the charge counts down beside the bar; `BATTERY -> HOME` when it no longer covers the way home with its margin |
| A long flight under failures (set aside) | `TO GOAL`, `GOAL REACHED`, then `TO GOAL` again for the start, under the flicker and the stream's failures |
| A goal outside the location (set aside) | the exploration, then `BATTERY -> HOME` and the way back |
| The survey | `SURVEY   GOAL N`, the count of the goals the survey has given the vehicle, the memory growing round the trail; `SURVEY DONE -> HOME` when no frontier is left, `SURVEY COMPLETE`, `LANDING`, `LANDED` |
| The open sky on the hybrid profile, a satellite fault played | `GNSS TRUSTED`; `GNSS DISTRUSTED   FAULT JAM` in amber from the second the relay begins the fault (the vehicle reads it on the next fix, so the fault's name and the verdict appear together: r2921, a jam and a walk); `GNSS DISTRUSTED` for the five seconds the trust waits after the fault's end; `GNSS BACK` |

## What Is Planned And Not Yet Runnable

So that nobody searches for a script that does not exist. The roadmap
([`roadmap.md`](roadmap.md)) carries, undelivered as of 2026-11-05:

- **item 11** — valid 3D static maps for new environments, by the survey;
- **item 15** — cooperative traffic over a channel that behaves like radio,
  and a shared frame without GNSS; until then the cooperative scenario above
  is a test bench for the separation algorithm, not a model of the air;
- **item 21** — doors and bodies that move slowly; today a moving body leaves
  a trail in the map until the sensor looks there again (the memory forgets
  nothing by time, K10);
- **item 22** — passive navigation without illumination, thermal-inertial;
- **item 27** — what a real vehicle needs after the safety block: the drivers,
  the calibration, the time in hardware, the bench in the loop;
- **item 30** — the airframe's size; **item 37** — the VOXL 2 on the board;
- **item 36** — the acceptance rules on the stepped simulator;
- **item 39** — the open sky's downward camera, its absolute correction
  without the signal and its speed (stages 3 to 5);
- **item 41** — loop closure over the flight's keyframes;
- **item 42** — the flight's record in a viewer without the stack.

None of these has a command yet. What exists is in the two tables above.
