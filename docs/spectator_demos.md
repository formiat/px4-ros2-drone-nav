# Environment Spectator Demos

Launch a downloaded environment without PX4, ROS, RViz, lidar, or a mission
(the urban world; another with `ENVIRONMENT_DEMO_ID=<id>`):

```bash
./scripts/sim_environment_demo.sh
```

Gazebo's free camera is the spectator: use its normal mouse and keyboard camera
controls to inspect the world. The demo materializes local visual resources and
does not require a network connection after the relevant environment assets have
been fetched.

Its position, orientation, and world-space forward direction are logged once
per second by default in `log/environment_demo/<environment-id>/gz_gui_free_camera.jsonl`.
Override the cadence or destination with `GZ_GUI_CAMERA_LOG_INTERVAL_S` and
`GZ_GUI_CAMERA_LOG_FILE`.

Available IDs are:

```text
finals_prize_round_world_07
cave_circuit_practice_01
urban_circuit_practice_01
tunnel_circuit_practice_01
cave_world
industrial_warehouse
aws_robomaker_small_warehouse
aws_robomaker_hospital
```

The first three IDs use versioned release artifacts. The remaining IDs are
local evaluation candidates and report a clear error if their cached source
assets are absent.

The 3D lidar is the one lidar profile (`LIDAR_PROFILE=3d`). A flight by a
survey's map hands the map to the obstacle memory as its first content
(`MEMORY_PRIOR_OCCUPANCY_3D_PATH`, roadmap item 11). The planner's static mode
(`ENABLE_STATIC_MAP=true`, `STATIC_OCCUPANCY_3D_PATH`) refuses to start without
an occupancy and certifies no route today (the debt register).

Since roadmap item 14 closed, every simulation entry point flies on cameras:
`CAMERA_PROFILE=stereo_tof` mounts a forward stereo pair (1280 x 960, 120
degrees, 0.20 m baseline, 7.5 Hz) and two 8 x 8 time-of-flight sensors looking
up and down, and `NAVIGATION_SENSOR_PROFILE=stereo_tof` navigates on them with
the lidar absent from the vehicle model
([`docs/camera_perception.md`](camera_perception.md)). The 3D lidar
remains available on request:

```bash
./scripts/sim_urban_point_to_point_lidar_headless.sh
```

The sensor set and the position source are independent switches. The
combinations flown have names of their own; the switches underneath still
make any other:

```bash
# Cameras, no GNSS - the repository default
./scripts/sim_urban_point_to_point_gui.sh

# 3D lidar, no GNSS
./scripts/sim_urban_point_to_point_lidar_gui.sh

# Cameras, with GNSS
./scripts/sim_urban_point_to_point_gnss_gui.sh

# 3D lidar, with GNSS: no name of its own, the switches underneath
CAMERA_PROFILE=none NAVIGATION_SENSOR_PROFILE=lidar LOCALIZATION_PROFILE=gnss \
  ./scripts/sim_urban_point_to_point_gui.sh
```

The estimator is not named when GNSS is left off: each sensor set has its own
default, and the two cannot be crossed, since `visual_inertial` needs the
cameras mounted and `lidar_inertial` has no scans to register without a lidar
([`docs/localization.md`](localization.md)). The same variables work on
`sim_urban_point_to_point_headless.sh`.

The sensor set is visible in the GUI and the position source is not. With the
lidar the vehicle carries the sensor, RViz shows a full spherical scan, the
obstacle memory fills in every direction to about 35 m and the flights run at
2.4 to 2.7 m/s; with the cameras there is a forward depth cone about 5.2 m
deep and two small time-of-flight cones, memory grows only where the vehicle
has looked, the vehicle turns to face where it is going, and the flights run at
1.5 to 1.8 m/s. GNSS changes only what EKF2 fuses as its position, so the
airframe, the sensors, the world and every RViz layer look the same; where it
shows is the records, in the profile the runtime manifest names and in how far
the true position stood from the goal at its acknowledgement.

`CAMERA_PROFILE=stereo_tof NAVIGATION_SENSOR_PROFILE=lidar` flies on the lidar
with the vision path in shadow beside it. `LIDAR_PROFILE=3d` still names the
3D perception pipeline and the vehicle wrapper either way. On the camera
profile the headless flights run on the textured GUI world instead of the
collision-only sensor world, which a camera sees nothing of, and
single-vehicle flights default to the `visual_inertial` localization profile:
no GNSS, no magnetometer, no lidar.

Unknown and free volume have identical traversability
and base cost; only confirmed occupied geometry is a hard spatial obstacle in
the code as it stands. The invariant as restated on 2026-09-23 admits one more
measured prohibition, space the sensor looked at and could not see (smoke,
darkness), which roadmap item 18 delivers; space the sensor has not looked at
stays free ([`docs/navigation_architecture_remediation.md`](navigation_architecture_remediation.md)).

Acceptance uses the urban environment, no static map, and only the 3D profile:

```bash
./scripts/sim_urban_point_to_point_headless.sh
```

Every run writes `log/runs/<run-id>/manifest.json`. The manifest binds the exact
Git commit, navigation configuration, world, mission scenario, and runtime
profile by SHA-256. When constrained-volume validation is enabled, a
transient-local subscriber also retains the exact observed/occupied bit words
for that volume in a revisioned `raw_snapshot_3d_revision_<revision>.json`
artifact. The headless acceptance gate verifies the artifact hash and payload,
zero ownership gaps, greater than 97 percent post-bootstrap route availability,
fewer than 3 percent of post-bootstrap ticks in ordinary no-route holds, the
measured planner p95 target, and every admitted successor-reserve proof (see
`docs/testing.md`, "Headless Acceptance Gate", for the thresholds and why).
Set `DRONE_GAZEBO_RUN_ID` and `DRONE_GAZEBO_LOG_DIR` when several acceptance
runs must remain independently discoverable.

No-static single-vehicle headless runs automatically enable the persistent-3D
acceptance gate. Repeated acceptance runs must be sequential and use distinct
`DRONE_GAZEBO_RUN_ID` and `DRONE_GAZEBO_LOG_DIR` values so their manifests,
metrics, and raw-volume snapshots remain independently auditable. Optional
route-volume bounds are consumed only by the headless evaluator and are never
supplied to mapping or planning.

When `POINT_TO_POINT_SCENARIO_PATH` is set, the scenario owns its waypoint
sequence unless `MISSION_GOALS_XYZ_M` is also supplied explicitly.
