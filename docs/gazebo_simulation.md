# Gazebo Simulation

The simulator run combines Gazebo, PX4 SITL, ROS 2, the navigation nodes, and
optional RViz. The world is the imported Urban Circuit environment, but the
navigation stack is not tied to one scenario.

## World Files

`drone_city_nav/worlds/urban_circuit_practice_01.world3d.json` declares the map
frame, the map-to-SDF transform, the Occupancy3D grid, and the flight envelope.
Gazebo geometry (collision, sensor, and GUI worlds) is produced by the
environment artifact pipeline into
`external/environment-artifacts/derived/<environment>/runtime/` and selected
through `scripts/prepare_environment_simulation.py`. Static planning loads raw
occupancy and its derived topology separately when an environment ships them;
no-static planning uses lidar only, which is what every current mission runs.

## Drone Model

The launch scripts use a PX4-spawned `x500_lidar_3d_0` model with the 3D
lidar (or, on the camera profile, the stereo pair and the time-of-flight
sensors in its place). Gazebo publishes the lidar cloud on a Gazebo topic, and
the launch file starts a `ros_gz_bridge` parameter bridge that remaps it to
`/lidar_3d/points`.

The lidar topic configured in `city_nav.launch.py` is:

```text
/world/<world name>/model/x500_lidar_3d_0/link/link/sensor/lidar_3d_v1/scan/points
```

## PX4 SITL

PX4 publishes vehicle state topics such as:

- `/fmu/out/vehicle_local_position_v1`
- `/fmu/out/vehicle_attitude`
- `/fmu/out/vehicle_status_v1`

The offboard node publishes:

- `/fmu/in/offboard_control_mode`
- `/fmu/in/trajectory_setpoint`
- `/fmu/in/vehicle_command`

PX4 local coordinates are aligned with the planner map through configured
origin parameters such as `px4_local_origin_x_m` and `px4_local_origin_y_m`
and the `px4_to_map_m00..m11` matrix. PX4 reports NED positions (X north, Y
east) while Gazebo worlds are ENU, so the launch derives the matrix from the
world's `map_to_sdf`: a world whose map frame equals the SDF frame (Urban
Circuit) receives the axis swap `(0, 1, 1, 0)`, while a world that already
swaps its map axes keeps the identity. Every node that turns a PX4 pose into
map coordinates, including the mission monitor, receives the same matrix.

The autopilot's IMU reaches the stack as `/fmu/out/sensor_combined` at every
sample, 250 Hz: `scripts/setup_px4_autopilot.sh` gives the topic a rate limit
of 1000 Hz in the client's `dds_topics.yaml` (specification K53). Without one
the uXRCE-DDS client polls a topic every 10 ms and sends whichever sample is
current, one in 2.5, chosen by the order of the autopilot's threads: two
flights with the same seeds read different samples from the first tenth of a
second (r2910, r2911), and the estimators levelled on different rests.

## The Middleware's Transports

The container runs Fast DDS with `docker/fastdds_profiles.xml`
(`FASTRTPS_DEFAULT_PROFILES_FILE`, `scripts/container_run.sh`, the container
sharing the host's `/dev/shm`): a shared-memory segment of 64 MB that carries
messages up to 16 MB, UDP beside it. A participant stopped from outside leaves
its segment behind; `scripts/stop_sim.sh` removes what no living process holds
(`scripts/fastdds_shm_cleanup.py`, the test of Fast DDS's own `fastdds shm clean`): ten
hours of flights had left 5.6 GB on the host, 2.9 GB of it swapped out, and the
camera flights' real-time factor under A7's floor in seven attempts of eleven
(2026-11-06; 0.85 to 0.89 in five of six after). The default segment takes 512 KB and
sends the rest over UDP, where the kernel's 208 KB receive buffer loses
fragments of the pair's 3.7 MB frames: the stack bag's recorder lost 14
percent of them in flight (r2874) and half of them in a measurement
(`tools/dds_frames.py`), none through the segment (r2875). The transport's
delivery times the mission check reads are unchanged by it.

## Heading Source

The simulated magnetometer is not usable as a heading source in this SITL
(gz-sim 8.11, gz-sensors 8.2.2, PX4 v1.17). Measured against the simulator's
true attitude over several urban flights, the EKF heading sat five to six
degrees off at hover and wandered with a standard deviation of 2.2 degrees in
flight, with excursions past ten degrees. The error did not follow the world's
magnetic field (the world model was rotated by 41.6 degrees and the sensor's
azimuth moved by 3) and did not respond to `EKF2_MAG_DECL`, `EKF2_DECL_TYPE`
or `EKF2_MAG_TYPE`; the sensor itself holds the field's direction to 0.03
degrees against the true attitude (r2842, r2843, `tools/magnetic_heading.py`),
so the offset is the autopilot's fusion of it, and the stereo estimate reads
the sensor (K60). A lidar map built with that heading copies every wall a
metre sideways at the integration range, and the copies open and close
passages the planner is trying to use.

On the `gnss` localization profile the single-vehicle simulation therefore
hands the autopilot the heading a calibrated attitude reference would give: `simulation_heading_source_node`
takes the simulator's true attitude, adds a slowly wandering bias (0.5 degree
standard deviation, 60 s correlation time) and 0.3 degree of white noise, and
publishes it through PX4's external vision interface as orientation only.
`scripts/run_drone_nav_sim.sh` enables it on that profile
(`ENABLE_SIMULATION_HEADING_SOURCE=true`, PX4 parameters `EKF2_EV_CTRL 8`,
`EKF2_MAG_TYPE 5`, `EKF2_EV_NOISE_MD 1`, `EKF2_EVA_NOISE 0.01`);
`ENABLE_SIMULATION_HEADING_SOURCE=false` restores the magnetometer. With the
source enabled the measured heading error is 0.85 to 1.5 degrees standard
deviation. The default profiles, `visual_inertial` on the stereo sensor set
and `lidar_inertial` on the lidar, run no heading source: the heading is the
estimator's ([localization.md](localization.md)).

**Real time on the camera profile (roadmap item 16, stage 0).** The simulated
autopilot runs in lockstep, so its clock is the simulation clock, and
synchronising it with the agent's wall clock is what failed: whenever the
simulation ran slower than the wall clock the autopilot reset the
synchronisation every 15 s or so, and each reset cost the navigation about a
second without an authoritative state (17 times in r531; the 1.7 s that lost
r518). `UXRCE_DDS_SYNCT` is 0 and the nodes map the autopilot's stamps with the
identity (`px4_clock_is_ros_clock`). The pair's images are taken from Gazebo
inside the process that matches them (`gazebo_stereo_depth_node`): over the
ROS-Gazebo bridge two 1280 x 960 RGB streams crossed DDS at 55 MB/s and the
simulator stalled behind that subscriber. The GPU is asked for its utilisation
every ten seconds, not every second, for the same reason. A flight then holds
a real-time factor of 0.93 to 0.97 at the mean. The mean flight speed is
measured on the wall clock, so foreign load on the host that slows the
simulation lowers it: flights under such load are not counted.

**Release assumption.** The navigation stack is validated only for a heading
of that quality: a standard deviation of about 1.5 degrees or better, from a
vision, GNSS-heading or calibrated attitude reference. It is not validated for
a compass-grade heading of 2 degrees and more; at that level the persistent
map smears and the stack's route stability degrades (measured in flights
r165 to r180: loops of 170 to 250 metres where a 40 metre passage existed).
The assumption is carried by one parameter,
`lidar_pose_heading_uncertainty_rad` of `obstacle_memory_3d_node`: the
persistent memory integrates beams only as far as the heading error keeps a
hit within two voxels of its surface, `2 * resolution / tan(sigma)`. The
sensor braking contract needs a guaranteed detection range of 14 metres (the
1 degree lidar resolves a 0.25 m voxel with two beams inside 14.3 m), so at
0.25 m voxels the heading error may not exceed 2 degrees (0.036 rad) before
the two contracts conflict. Set the parameter to the actual heading
uncertainty of the vehicle's source; the configured 0.026 rad (1.5 degrees,
19 m of range) is the upper end of the simulation source's measured error.
The compass-era 0.038 rad (2.2 degrees) bounded the integration to 13 m.

## Spawn, Start, And Goal

The default configuration uses:

- start: `(54.0, 54.0)`
- goal: `(216.0, 378.0)`
- takeoff climb: `2.0 m` above the spawn point
- PX4 local origin: `(54.0, 54.0)`

These values are configured in `drone_city_nav/config/urban_mvp.yaml` for the
planner, offboard node, obstacle memory node, and mission monitor.

The X500 wrapper also loads `DroneContactSystem`. The simulation runner prepends
the package install library directory to `GZ_SIM_SYSTEM_PLUGIN_PATH`, and the ROS
launch bridges `/drone_city_nav/drone_contacts` from `gz.msgs.Contacts` to
`ros_gz_interfaces/msg/Contacts`. Do not replace this with a distance or lidar
heuristic: Gazebo physics contact is the source of truth for a crash.

When changing the scenario, keep these values consistent across nodes.

The cooperative traffic mission does not duplicate these values. Its map starts
and goals live in `drone_city_nav/config/cooperative_traffic_urban_scenario.json`;
Gazebo spawns are derived automatically from the world's `map_to_sdf` transform.
At runtime, `simulation_truth_adapter_node` converts Gazebo dynamic poses back
to map coordinates and the referee blocks mission start until every navigation
pose agrees with physical truth.

### A Start And A Goal Inside The World

A world of tunnels, caverns or rooms is a set of shells in an empty space, and
the space round the shells is as free as the space inside them. On 2026-11-05
the project owner saw the finals flight start behind the location's walls: the
scenario tool had taken "the largest free space under a ceiling" for the world,
and the void round the tunnels has ceilings (the tunnels above it), floors (the
ones below) and a hundred times the world's volume. Both held-out scenarios
stood on the outside of a tunnel's shell, and thirty flights were flown there
(roadmap item 33). A start or a goal is therefore never taken on one test:
it is proven inside by tests that do not share a way of failing
(`tools/scenario_inside.py`, specification K63), each on the world's truth
voxelization, the start read after its takeoff climb:

| Test | What it reads | What it cannot see |
|---|---|---|
| **rays** | What the point sees: 128 rays over the sphere, the share that meets a surface within 40 m (`scripts/world_enclosure.py`). Inside the finals world 0.99 at the first percentile, in its void 0.63 at the 99th; the start flown until 2026-11-05 read 0.62. Inside at 0.90 or more. | A small closed pocket in a wall reads as inside: the tiles' vote rules it out. |
| **tiles** | What the world is made of: its own parts in the SDF (the staging area and every tile, each with a pose) vote for the free component holding the point 1.5 m over the most of their origins; the point is in it. | A part's origin is not always on its floor (36 of 117 on the finals world lie in the void), so the parts vote and never decide alone. |
| **shells** | Where the tiles' component is sealed from the grid's faces, the point is sealed too (a flood from the faces). | A world with an open entrance is joined to the faces whole (Urban: its staging area is open), and the flood tells nothing; the rays hold there. |
| **floor** | A floor under the point within 8 m and a ceiling over it within 25 m. | The void between two tunnels has both: this test passed the faulty start. |

Every test passes for every point, or the scenario is not flown. The proof is
written into the scenario file (`inside`: the grid's hash, the world's figures,
each point's readings); `tools/heldout_scenario.py` writes it as it draws a
scenario and refuses one it cannot prove, and the flight's check measures the
rays again on the truth grid of every flight whose scenario carries a proof
(`OK: the scenario's start and goals lie inside the world`). The tool also
draws the grid's slice at each point's height (`--pictures`: the void grey, the
world white, the point red) for the eye that found the fault. A scenario
written by hand (the Urban ones) is proven the same way after any change of
its start or goal; the open sky has no inside and carries no proof. A
recording is looked at before it is kept: the convex side of a tunnel beside
the pad is the void.

## Static World Generation

The planner static obstacle source is configured with:

```yaml
use_static_map: true
static_occupancy_3d_path: <environment occupancy3d>
static_free_space_topology_3d_path: <environment topology3d>
```

Both paths default to empty because every current mission runs no-static; an
environment that ships a static map exports them through
`scripts/prepare_environment_simulation.py` and compiles its topology with
`scripts/compile_environment_topology.py`, as documented in `world3d.md`.
Occupied voxels are physical geometry only. Clearance bands remain ranking
costs.

## Changing The Environment

When changing the world:

1. Update its World3D specification.
2. Rebuild the environment artifacts and, if it ships a static map, recompile
   its FreeSpaceTopology3D.
3. Update grid bounds in `urban_mvp.yaml` if the navigable area changes.
4. Update start/goal/origin values consistently.
5. Check RViz overlays against Gazebo geometry.
6. Run a headless smoke test before relying on GUI behavior.

The relevant grid defaults are:

```yaml
planning_grid_resolution_m: 0.5
planning_grid_width_m: 345.0
planning_grid_height_m: 525.0
planning_grid_origin_x: -30.0
planning_grid_origin_y: -30.0
```

## GUI Camera

The GUI launch asks the Gazebo `CameraTracking` GUI plugin to follow
`x500_lidar_3d_0`. Useful environment variables:

- `ENABLE_GZ_GUI_FOLLOW_CAMERA=false`
- `ENABLE_RVIZ_FOLLOW_CAMERA=false`
- `GZ_GUI_FOLLOW_TARGET=<model>`
- `GZ_GUI_FOLLOW_OFFSET="-7 0 3.5"`
- `MULTI_VEHICLE_SPECTATOR_INITIAL_VEHICLE_ID=<scenario vehicle ID>`
- `MULTI_VEHICLE_SPECTATOR_RESELECTION_POLICY=first_living|next_living`

## Known Gazebo-Specific Issues

- Stale Gazebo or PX4 processes can keep ports/resources busy. Use
  `./scripts/stop_sim.sh`.
- GUI display forwarding can fail on restrictive X11/Wayland setups;
  `tools/virtual_display.sh` runs the same windows on a virtual display.
- RViz navigation debug uses the `gazebo_map` fixed frame plus the
  `gazebo_aligned_map_tf` transform from the launch file, derived from the
  world's `map_to_sdf`. A world whose map frame equals the SDF frame (Urban
  Circuit) gets the identity transform, while a world that swaps its
  horizontal axes and flips Z gets the matching rotation. Every overlay
  publisher receives the matching `gazebo_aligned_rviz_axes_swapped`
  parameter.
- Multiple simultaneous Gazebo instances are not supported by the standard
  workflow.

## Simulation Responsibilities

Gazebo is the physics and sensor environment. It should not contain navigation
logic. The world defines geometry, models, plugins, and sensor output. The ROS
nodes decide how to interpret that data and how to control PX4.

Keep these responsibilities separate:

- Gazebo world: buildings, ground, drone model, sensor placement;
- PX4 SITL: vehicle state, arming, offboard mode, low-level control;
- ROS navigation stack: mapping, planning, trajectory generation, setpoints;
- RViz: visualization and debug interpretation.

This separation matters when debugging. A bad trajectory color is rarely a
Gazebo problem. A shifted lidar point cloud can be a Gazebo frame, TF, origin,
or compensation problem. A drone that refuses offboard control may be PX4 state
or arming rather than planner geometry.

## World Artifact Consistency

A world's World3D specification and its Gazebo geometry must describe the same
buildings, so rendering, physics, and static planning cannot disagree.

When editing a world, verify:

- ordinary building positions and sizes in Gazebo;
- the Occupancy3D artifact matches the World3D specification;
- all passage orientations and constrained envelopes are represented in
  Occupancy3D;
- map origin relative to PX4 local origin;
- grid bounds cover the full mission;
- spawn and goal are inside navigable area;
- RViz static Occupancy3D points overlay the visible city.

The runner configures the lidar visibility mask from the resolved
`ENABLE_STATIC_MAP` mode. Static lidar excludes simulation-only occluders
because Occupancy3D is authoritative. No-static lidar observes the physical
geometry, so every passage is observed rather than assumed.

The static map should remain raw. Do not pre-inflate buildings in the map to
"help" the planner. MPPI derives categorical risk bands from the occupied
distance field.

## Spawn And Goal Consistency

The spawn pose, PX4 local origin, and mission goal are coupled. A mismatch can
look like a planner bug because navigation and RViz operate in map coordinates
while Gazebo renders world coordinates.

Useful checks:

- the drone spawns where RViz says it spawns;
- the goal marker is reachable and not inside a raw occupied cell;
- the first planned segment starts near the drone, not offset by a map origin
  error;
- lidar points align with static map buildings while the drone is stationary.

If these checks fail, fix coordinate configuration before tuning planning or
control.

## Clocks

Gazebo steps the world 4 ms at a time and throttles itself to
`<real_time_factor>` of the wall clock; PX4 SITL runs in lockstep and its
stamps are the simulation clock (`UXRCE_DDS_SYNCT=0`); every ROS node runs
with `use_sim_time` and reads `/clock` from the bridge. The factor is a
parameter of the run, `REAL_TIME_FACTOR` (1.0 unless set; above 1 a stress
flight, roadmap item 38), which
`scripts/prepare_environment_simulation.py` writes into the worlds it
installs ([configuration.md](configuration.md), specification K25).

The audit of roadmap item 20 stage 0 (2026-10-05) sorted every place where a
single-vehicle node read the wall or the monotonic clock: twelve wall timers
in nine sources and the monotonic clock in 62. A period or a freshness
watchdog keeps the node clock, so it slows with the world; a compute budget
or a measured duration keeps the monotonic clock, because it measures the
host (specification K24).

| What | Where | Clock since the audit |
|---|---|---|
| Planning tick (50 Hz) and its phase offset | `production_mppi_node_runtime.cpp`, `production_mppi_node_interfaces.cpp` | node (was wall) |
| Offboard tick (20 ms) | `mppi_offboard_node.cpp` | node (was wall) |
| Planner heartbeat (250 ms); its age at the offboard (1.0 s, land after 5.0 s) | `production_mppi_node_interfaces.cpp`, `mppi_offboard_node.cpp` | node (was wall, monotonic) |
| Reachability flood (10 s), mission summary (5 s) | `mission_monitor_node.cpp` | node (was wall) |
| Obstacle memory transport period (10 Hz), snapshot periods, display cloud period | `obstacle_memory_transport_3d.cpp`, `obstacle_memory_transport_policy_3d.cpp` | node (was monotonic) |
| ESDF build rate (5 Hz) and its retry moments | `world/world_pipeline_3d.cpp`, `world/observed_world_builder_3d.cpp` | node, handed over by the controller (was monotonic) |
| Ages of poses, scans, frames, horizons against their stamps (78 reads) | every node | node (already) |
| Scan age the lidar-inertial estimator lets go (K23), the camera estimator's frame ages | the estimators | node (already) |
| The carried light's schedule, the camera stream's faults | `scripts/carried_light.py`, `drone_fault_relays/src/bin/camera_stream_faults.rs` | Gazebo's clock and the frames' own stamps (already) |
| Planner budget (150 ms), horizon assembly (12 ms), every `*_ms` duration of the tick, the memory, the estimators | planner, assembler, nodes | monotonic: they measure the host |
| Receipt moment of the autopilot's local state, for the admission of its stamps | `production_mppi_node_navigation_input.cpp` | monotonic on purpose: the autopilot's clock must not run ahead of the receipts by more than a quarter of a second, which a sample every 20 ms holds at any factor flown |
| Receipt moment of the autopilot's status, for the admission of its stamps | `production_mppi_node_inputs.cpp` | node (was monotonic): at a factor of 2.0 a status every half second ran a quarter of a second ahead of its monotonic receipts, the whole of the admission's lead, and the planner refused its ticks for seconds (r4181, r4182) |
| Diagnostics file flush, queue latency of the memory worker, producer identity | sinks and workers | monotonic or system: diagnostics |
| Mission monitor's 100 ms before shutdown | `mission_monitor_node.cpp` | wall: process teardown |
| Resource sampler (1 s), pose and setpoint captures | `scripts/capture_*.py` | wall: they measure the host; the pose capture records both clocks |
| Cooperative agent, referee, spectator, diagnostics multiplexer, truth adapter | multi-vehicle launch only | wall, until roadmap item 15 flies them |

A timer on the node clock fires on the clock's own grain, one physics step:
at a factor of 1.0 the planning loop ran 37.7 to 39.5 times a simulated
second against 40.6 to 41.6 a wall second on the wall timer, and both
acceptance series stayed inside the base's spread (r1073 to r1082). A wait
on the node clock inside a worker thread (the memory's transport, the ESDF
builds) asks the clock again every 2 ms, since a condition variable cannot
wait on a clock that is not the host's.

What a flight slowed against the wall clock still gets for nothing is what
stays on the monotonic clock: at 0.5 the tick's 22 ms are 11 ms of flight,
the planner's 150 ms budget 75 ms, and the observation reaches the tick 168
ms old instead of 260 to 296 (r1088). The numbers are in specification K25
and the rule that follows from them in [testing.md](testing.md).

## Headless Versus GUI Runs

GUI runs are better for visual inspection. Headless runs are better for repeat
checks, script automation, and quality validation. Both should use the same
navigation configuration.

Use GUI when investigating:

- visual trajectory shape;
- RViz color interpretation;
- Gazebo model placement;
- obvious vehicle motion anomalies.

Use headless when investigating:

- regression checks;
- mission completion;
- planner timing;
- blackbox metrics;
- repeated comparison after a parameter change.

Do not rely only on visual judgment. A trajectory can look slightly worse but
track better, or look smooth while producing excessive setpoint lag.

## Simulation Change Checklist

After changing simulation assets or launch setup:

1. Stop old Gazebo and PX4 processes.
2. Start a clean GUI run and confirm model placement.
3. Verify static map and raw obstacle grid in RViz.
4. Confirm lidar points align with visible obstacles.
5. Confirm start and goal are valid: inside the world by `tools/scenario_inside.py` (above), the proof
   written into the scenario, its slices looked at.
6. Run a headless smoke test.
7. Inspect logs for unexpected replans or frame warnings.

This checklist catches environment problems before they are misdiagnosed as
planner or controller regressions.

## Camera Sensor Set

`drone_city_nav/models/stereo_tof_v1` is the sensor set of roadmap item 14
and the default of every flight: `CAMERA_PROFILE=stereo_tof` mounts it, and
`NAVIGATION_SENSOR_PROFILE=stereo_tof` removes the lidar include and its joint
from the materialized vehicle model (`configure_drone_lidar_model.py
--without-lidar`), so nothing but the pair and the two time-of-flight sensors
observes obstacles. With `NAVIGATION_SENSOR_PROFILE=lidar` the set rides
beside the lidar and the vision path runs in shadow. The cameras run at
7.5 Hz: at 15 Hz the workstation no longer held the rest of the stack in real
time beside the textured render, the image bridge and the matcher (r478 to
r480). The pair sits on a
nose mount ahead of the rotor discs and publishes RGB: an `L8` image is
converted on the CPU in the simulator's render thread, and with two 1280 x 960
cameras at 15 Hz that held the simulation at a real-time factor of 0.39 (0.45
at 10 Hz, 0.60 at 960 x 720, 0.89 at 640 x 480) with the GPU 17 percent busy;
RGB runs at 0.99 on the sensor world and 0.84 to 0.90 on the GUI world. The
cameras' visibility mask leaves out the vehicle's own GUI markers, which
filled a third of the frame, and the grey collision proxies the lidar reads.

The pair's images do not cross the ROS-Gazebo bridge. Two 1280 x 960 RGB
streams through `parameter_bridge` and DDS are 55 MB/s, and the simulator
stalled behind that subscriber: with the pair rendering and the navigation
stack idle the real-time factor was under 0.9 for 16 to 24 percent of the
seconds through the bridge and for 3 percent with a Gazebo subscriber in its
place. `gazebo_stereo_depth_node` hosts the depth node beside a simulation-only
image source that takes the images from Gazebo inside the same process and
hands them over as grey frames without a copy, the way a camera driver and a
matcher share memory on a vehicle; `stereo_depth_node` is the same node fed
over ROS. Only the two time-of-flight clouds still use the bridge.

The headless flights run on `world_sensor.sdf`, a collision-only
materialization with no textures and no lights; a camera sees nothing there.
With the camera profile on, both headless targets run on
`world_gui.sdf`, whose surfaces carry the environment's own textures. On it
semi-global matching (OpenCV `StereoSGBM`, 256 disparities) recovers depth on
98 to 100 percent of the pixels at every range, with a disparity error of 0.11
to 0.17 px at the median and 0.29 to 0.49 px at p90: 98 percent of the pixels
at 4 to 6 m are within one 0.25 m voxel of the simulator's depth, 85 percent
at 6 to 8 m, 66 percent at 8 to 10 m. One full-resolution pair costs 103 ms on
the CPU, a half-resolution one 15 ms. A frame's stamp is its render time within
one frame period (-0.02 to -0.04 s against the true pose, 232 frames).

`evaluation_depth_left` is the simulator's depth at the left camera, for
measuring against only: nothing in the perception, planning or control path
may subscribe to it, and a sensor nobody subscribes to is not rendered.
`evaluation_depth_right` is the same at the right camera; the two are what the
smoke model lays the smoke over each frame by (roadmap item 18 stage 1), and
nothing else subscribes to them.

The cameras' noise is a Gaussian of 0.03 that gz-rendering raises to the
power 2.1 and adds to the linear colour: 1.2 levels of 255 on the grey 30 to
50 the dark location's lit surfaces show (specification A12).

**Smoke** is not Gazebo's: its particles are unlit and scatter the depth
sensors by a fixed chance whatever the path, and its scene fog acts on no
sensor. `SMOKE_ZONES` puts boxes of smoke in the location that
`simulation_smoke_sensor_node` lays over every sensor between the simulator
and the vehicle's drivers ([`obstacle_mapping.md`](obstacle_mapping.md),
"Smoke In The Simulator", specification A13).

## The Real Vehicle's Imperfections

`IMPERFECTIONS=nominal` (roadmap item 35, specification K52) flies the vehicle
with the imperfections a real one has, each a measurement from a source on
this machine (`tools/imperfections_sources.py` prints them with their
sources), and `IMPERFECTION_SEED` draws their random parts, so the manifest
reproduces a flight. Five families, `IMPERFECTIONS=nominal_<family>` for one
alone: `imu`, the bias walk of the EuRoC imu0 calibration written by
`scripts/configure_imperfections.py` into a runtime copy of `x500_base` as the
model's dynamic bias (the element takes the walk's density; the x500 model
has white noise and no bias); `vibration`, the rotors' wrench at 55 Hz on
`base_link` with the NTU VIRAL eee_01 amplitudes (`drone_vibration_system`,
a simulation plugin in the runtime vehicle model only); `extrinsics`, the
sensor set's include turned by the calibration's residual of 0.08 degrees
about pitch and yaw while the stack reads the nominal pose; `stamps`, the IMU
stream's jitter and gaps as the recording shows them (the K28 relay's
`jitter` profile, `IMU_FAULTS=jitter`), the frames' stamp moved 2 ms by the
stream relay, the lidar's sweeps delivered with a real driver's cadence
spread (`scripts/lidar_sweep_jitter.py`, the bridge reading
`lidar_scan_topic_suffix:=/relayed`); `magnetometer`, the IIS2MDC's white
noise the x500 model's own note names, written into the runtime copy of
`x500_base`. The field's slow disturbance beside a vehicle's currents and a
building's steel is a scenario of its own, `MAGNETIC_DISTURBANCE=ntu`: a relay
(`scripts/magnetometer_disturbance.py`) adds the NTU vehicle's 1.06 uT over
9.3 s on the readings' stamps and the camera process reads
`magnetometer_topic_suffix:=/relayed` (gz-sensors' magnetometer never moves a
dynamic bias in the model). The relays are evaluation components;
no production node reads the variable (the contract test holds it there),
and the IMU relay writes an evidence row every 2500 samples (the relayed
period's mean, deviation and largest gap; the rms of each axis'
sample-to-sample difference, where the rotors' ripple shows). The
acceptance series fly under the profile by default (`tools/series2.sh`, F21);
`IMPERFECTIONS=` empties it for the clean vehicle.

## The Simulator Waits For The Onboard Loop

Roadmap item 36 (specification K53) adds two simulation processes nobody
tells the vehicle about. `budget_relay_node` (`BUDGET_RELAY=on`) carries the
loop's outputs through `/budgeted` topics and holds each until it is as old
on the simulation clock as the host of record measured it at its consumer
(`launch/budget_relay.py` rewires the consumers through their topic
parameters and the camera estimator through a node-specific remap, and the
estimators publish their odometry to the relay, which publishes it to the
autopilot's topic). `scripts/step_controller.py` (`STEP_CONTROLLER=on`)
starts the world paused and seeded (`gz sim --seed`), pauses it again should
anything set it running, and advances it `STEP_MS` milliseconds at a time by
`WorldControl` with `pause` and `multi_step` in one request (the message's
default would set the world running); after each step it publishes the step's
number on `/drone_city_nav/step` and waits for `/drone_city_nav/step_ack/<name>`
from every expected node: the onboard nodes behind `step_ack_enabled` (the
acknowledgement rides the callback group of the node's heavy work and waits
for its worker to finish what it is on) and the pilot, whose ticks run on the
steps. The world then moves only when the loop has finished with the step. Under
the controller every sensor's noise but the IMU's is removed from the runtime
models (`configure_imperfections.py --imu-noise-alone`): gz-sensors draws every
sensor's noise from the process's one generator, seeded by `--seed`, and gz-sim
runs the sensor systems' post-updates in parallel threads, so the IMU's draws
would otherwise interleave with the other sensors' as the threads run (r2904 to
r2907); the autopilot marks the noiseless barometer and magnetometer stale at
rest, which the flight check reads as the mode's.
Measured on 2026-10-30: the flight's pace is the loop's (a wall speed of
0.34, 0 runaways, 22 ms a step), and two flights with the same seeds part at
9 s of flight (`docs/technical_debt.md`).
