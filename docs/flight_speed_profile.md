# Flight Speed Profile

Navigation uses one flight profile for every map and every world, the
vehicle's own: 15 m/s of cruise and of absolute speed limit and 5 m/s² of
maximum horizontal acceleration (6.5, 10 and 4 on the stereo set, whose
speed is its sensor's), which also bounds the lateral acceleration in turns
(`drone_city_nav/config/urban_mvp.yaml`; specification V3). The
ceiling sits above what the sensor-braking contract admits, so the sensors
decide the speed that is flown: about 6.8 m/s on the lidar under a roof,
2.6 on the stereo set. The planner, the finite-path stopping model and the
PX4 configuration receive the same values, and no simulation target of the
`Makefile` names one.

Override the profile for an individual run with environment variables:

```bash
CRUISE_SPEED_MPS=6.5 \
ABSOLUTE_SPEED_LIMIT_MPS=10 \
MAXIMUM_HORIZONTAL_ACCELERATION_MPS2=4 \
./scripts/sim_cooperative_traffic_urban_headless.sh
```

These values are independent of map source.

Run the finite cooperative civilian traffic mission in the imported Urban
Circuit Practice 01 environment. Both entrypoints use only 3D lidar and online
obstacle memory:

```bash
./scripts/sim_cooperative_traffic_urban_gui.sh
./scripts/sim_cooperative_traffic_urban_headless.sh
```

This target verifies and installs the versioned environment release artifacts,
materializes a Gazebo Harmonic collision world, leaves all static navigation
artifact paths empty, and launches the four-vehicle online-mapping scenario from
`drone_city_nav/config/cooperative_traffic_urban_scenario.json`.

Run the base single-drone no-static flight in the same environment:

```bash
./scripts/sim_urban_point_to_point_gui.sh
./scripts/sim_urban_point_to_point_headless.sh
```

The scenario is defined once in
`drone_city_nav/config/urban_circuit_practice_01_point_to_point_scenario.json`.
Its map-space launch pose is transformed by the world's `map_to_sdf` contract
for Gazebo, while the same pose sets the PX4 origin and the navigation start. The
headless target additionally validates the persistent full-3D planner, route
ownership continuity, successor reserve, physical route-volume traversal, and
measured runtime latency.

The finite scenario in
`drone_city_nav/config/cooperative_traffic_urban_scenario.json` launches two
pairs of civilian drones from opposite ends of the same urban corridor. The two
parallel routes of a pair start only 2 m apart, deliberately forcing cooperative
separation immediately after launch. Each pair carries opposing traffic through
the corridor. Every vehicle owns its own PX4, navigation, mapping, and MPPI
pipeline. All vehicles start and cruise at the same altitude; no fixed altitude
layers are assigned.

At 20 Hz, each vehicle publishes a typed `CooperativeFlightIntent` containing
its current state, physical footprint, bounded-validity MPPI horizon, and active
passage use. Every cooperative agent independently rejects stale or out-of-order
peer intents, predicts the continuous closest approach over a five-second
horizon, and optimizes a deterministic space-time maneuver against all current
conflicting trajectories together. Candidate plans combine continuous lateral or
vertical displacement with an optional bounded entry-time shift; safe plans are
ranked by separation, route progress, effort, and stable pair preference. Conflict
and incumbent-plan state are latched briefly and released with hysteresis. The
result is a soft planner preference and peer-separation cost, not a prohibited
grid, inflated obstacle, or hard exclusion volume; raw physical obstacles remain
the only hard collision constraint.

Static-map passage topology is derived offline from matching raw `Occupancy3D`
and `ESDF3D` artifacts. The generalized compiler classifies footprint-feasible
clearance topology, extracts arbitrarily oriented portal voxel patches, and
stores a sparse medial segment graph. It does not use roof presence, axis-aligned
portal assumptions, or all-pairs portal edges. This fingerprint-bound topology
is offline passage evidence for visualization, diagnostics, and optional
execution metadata; it is not a competing strategic route producer.

For route-associated passage execution, the planner samples route-orthogonal cross-sections from
raw `Occupancy3D`, validates the full drone footprint in both transverse axes,
and builds a varying local free-space envelope. Opposing traffic coordinates by
shared sparse segment resources and uses deterministic continuous offsets when
the measured volume provides enough separation. A narrow or otherwise
conflicting passage schedules entry time with deterministic right-of-way; an
active constrained span is never replaced mid-traversal. In no-static mode, peer
lidar returns are removed only from persistent obstacle memory. The unchanged
latest scan still reaches immediate safety validation, so cooperative filtering
cannot hide a real close-range obstacle.

The mission referee uses Gazebo ground truth only for readiness and physical
adjudication. Headless success requires all four drones to reach and physically
hold at their own goals, no vehicle destruction or building collision, and a
complete minimum-separation report. Both static-map and no-static-map workflows
are supported. The GUI spectator starts on `civilian_0` and uses cyclic
`next_living` selection.

Mission outcome and vehicle death are separate contracts. Mission failures never
request disarm. Force-disarm is owned only by the latched death lifecycle and is
accepted only for a physical Gazebo collision or a typed 5 m proximity death. A
vehicle that physically crashes has its death and disarm confirmed while the
survivors receive a typed objective for confirmed stationary position hold.

Stop all running simulation leftovers, including related Gazebo/PX4/ROS
processes and simulation containers:

```bash
./scripts/stop_sim.sh
```

Preview what would be stopped without killing anything:

```bash
./scripts/stop_sim.sh --dry-run
```

Gazebo GUI runs stop conflicting stale Gazebo simulator processes before
starting, because this project does not support multiple simultaneous Gazebo
instances on the same workstation. The cleanup is enabled by default and logs
all candidate containers and PIDs before terminating them. Use
`DRONE_GAZEBO_CLEAN_STALE_DRY_RUN=true` to list candidates without killing, or
`DRONE_GAZEBO_CLEAN_STALE_PROCESSES=false` only for intentional debugging.

By default, the Gazebo 3D view uses Gazebo's `CameraTracking` plugin. The
point-to-point mission follows the PX4-spawned model `x500_lidar_3d_0`;
multi-vehicle missions derive the model from the typed spectator selection. Disable the
camera with `ENABLE_GZ_GUI_FOLLOW_CAMERA=false`, change the point-to-point target
with `GZ_GUI_FOLLOW_TARGET`, or adjust the third-person camera offset with
`GZ_GUI_FOLLOW_OFFSET="-7 0 3.5"`. The runner waits for the initial model to appear
in the server scene before starting the GUI, then repeatedly publishes an
ID-aware native `CameraTrack` command until the resulting target state remains
stable. The conflicting `/gui/follow` service is intentionally not used.
Simulation unpause remains a separate Gazebo world-control operation.

Multi-vehicle scripts expose `MULTI_VEHICLE_SPECTATOR_INITIAL_VEHICLE_ID` and
`MULTI_VEHICLE_SPECTATOR_RESELECTION_POLICY`. The latter accepts `first_living`
or `next_living`. `first_living` always selects the lowest-index living scenario
vehicle; `next_living` scans forward from the destroyed vehicle and wraps at the
end of the scenario list. `MULTI_VEHICLE_SPECTATOR_RESELECTION_DELAY_S` controls
the handoff delay and defaults to three seconds.

By default, RViz also opens in a follow-camera debug view that targets the
visualization-only `drone_follow` TF frame. Disable that behavior with
`ENABLE_RVIZ_FOLLOW_CAMERA=false`; the runner will then open the top-down RViz
layout instead. This switch only changes RViz visualization and does not affect
navigation or offboard control.

After a GUI run, validate deterministic Gazebo launch diagnostics:

```bash
python3 scripts/validate_gazebo_gui_launch_log.py \
  log/gz_drone_nav.log \
  --gui-log log/gz_gui_drone_nav.log \
  --scene-diagnostics-dir log/gazebo_scene_debug
```

GUI runs keep Gazebo server/world orchestration output in
`log/gz_drone_nav.log` and Gazebo GUI client output in
`log/gz_gui_drone_nav.log`. The current free-camera position, orientation, and
world-space forward direction are sampled once per second in
`log/gz_gui_camera.jsonl`; set `GZ_GUI_CAMERA_LOG_INTERVAL_S` or
`GZ_GUI_CAMERA_LOG_FILE` to override that behavior. The launcher also captures
bounded Gazebo scene diagnostics under `log/gazebo_scene_debug/` by default.
Disable only the scene diagnostics with `ENABLE_GZ_SCENE_DIAGNOSTICS=false`
when you need a minimal run.

Run a headless smoke validation:

```bash
./scripts/sim_urban_point_to_point_headless.sh
```

Equivalent explicit command inside an interactive container shell:

```bash
make sim-urban-point-to-point-headless
```

Record a debug rosbag while the simulation is running:

```bash
./scripts/record_debug_bag.sh
```

The container targets use `build/`, `install/`, and `log/`.

Static mode loads an environment's raw Occupancy3D, its fingerprint-bound
FreeSpaceTopology3D, and its precomputed chunked ESDF3D in
`production_mppi_node`. Those artifacts are optional per environment; the
current Urban Circuit environment ships none of them and every mission flies
no-static. Static planning loads the separate free-space topology index as
optional static passage metadata. Route
production remains owned by the same persistent full-3D planner used in
no-static mode; the topology artifact does not instantiate a competing search
or route owner. There is no hand-authored planner centerline, semantic lane, or
nearest-portal selector.
No-static mode has one production perception pipeline. The 3D profile decodes
every organized scan into hit and miss beams, resolves the full 6DoF acquisition
pose, and integrates the rays into revisioned `unknown/free/occupied`
`Occupancy3D`. Dirty chunks update derived distance evidence without giving it
collision authority. Planning treats free and unknown identically; exact raw
occupied geometry remains the only hard spatial obstacle until roadmap item 18
adds the second measured one, space observed unobservable.

The static free-space topology index remains an optional compatibility
acceleration for static planning. It is not generated or consumed by
the no-static 3D pipeline. Source contracts are documented in
`docs/world3d.md`, `docs/obstacle_mapping.md`, and `docs/configuration.md`.

Obstacle topics follow a strict raw/runtime/debug contract.
`/drone_city_nav/obstacle_memory_status` is the lightweight per-update heartbeat.
For production navigation, `/drone_city_nav/raw_obstacle_snapshot_3d` and
`/drone_city_nav/raw_obstacle_delta_3d` carry adaptive base snapshots and the
latest cumulative dirty chunks. Persistent integration and DDS serialization
run on independent latest-value workers; superseded work is coalesced rather
than allowed to make sensor evidence stale. The larger debug representation is
published at a bounded cadence and is not deserialized by the planner. Raw grids
contain only direct sensor evidence. Each timestamp-aligned scan first publishes
`/drone_city_nav/latest_sensor_obstacle_scan`; while fresh, those physical hit
points validate the complete finite path without waiting for persistent-memory
integration. The planner builds a distance-derived risk field without
materializing inflated grids. Static mode instead loads raw Occupancy3D
directly.

RViz publishes the selected spectator's latest 3D returns on
`/drone_city_nav/current_lidar_returns_3d` and its downsampled accumulated
occupied voxels on `/drone_city_nav/raw_memory_obstacle_points_3d`. The current
cloud has queue depth one and no decay; accumulated memory is rate-limited.
Other vehicles retain only their lightweight pose and path displays.

All published targets and execution horizons use the configured flight envelope
`1.0 <= z < 32.0 m`. Raw collision checks use the drone's swept oriented 3D
footprint, including horizontal radius and upper/lower body extents. This is
physical vehicle geometry, not an inflated prohibited region; ESDF risk bands
remain finite route-ranking costs.

Every normal execution path uses the configured horizon duration and includes
an arrival speed profile within its own samples. Its final point has zero
translational velocity and yaw rate. No separate motion phase is appended after
the endpoint. Arrival shaping uses a conservative horizontal deceleration limit that is
independent of the larger acceleration available to ordinary static-map manoeuvres.
When a new valid receding-horizon path arrives it immediately supersedes the
previous path or a temporary no-executable position hold. If one planning
update cannot provide a replacement, both the remaining path geometry and its
remaining controls from the measured vehicle state are validated. A divergent
path is rebuilt from that measured state, with a complete arrival profile inside
the remaining control slots. It continues
only after complete raw-world validation and never past the previous deadline.
It therefore reaches its own terminal rest instead of being discarded solely
because the next update failed.

Production MPPI diagnostics are written as rate-limited JSON Lines under
`log/mppi/`; recent full records are also retained in a bounded ring and dumped
to `mppi_error_context.jsonl` when a collision episode begins.
The simulation wrapper prints the exact per-run artifact directory.
