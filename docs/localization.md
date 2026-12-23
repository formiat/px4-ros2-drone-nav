# Localization

Where the vehicle's position and heading come from, per localization
profile, and how the two estimators that replace GNSS and the magnetometer,
lidar-inertial odometry (LIO) and visual-inertial odometry (VIO, a stereo
MSCKF), work, are initialised, report their health and are measured. Both
correct their drift against a map of their own, which makes the pair a SLAM
system in the broad sense: localization and mapping at once, with map-based
relocalization and no pose graph or global optimization.
The autopilot's EKF2 remains the owner of the estimate in every profile:
obstacle memory, the controller and the offboard node read
`/fmu/out/vehicle_local_position_v1` and `/fmu/out/vehicle_attitude`, and
the NED to map transform is fixed by the scenario's start pose. Gazebo's
true pose is read by the evaluation and the mission check only; it never
enters the estimator or the control path.

## Profiles

`LOCALIZATION_PROFILE` selects the profile in `scripts/run_drone_nav_sim.sh`
and reaches the launch file as `localization_profile`; the runtime manifest
records it. No single-vehicle flight flies on GNSS unless it is asked to: the
default is the estimator the navigation sensors feed, `visual_inertial` on the
stereo sensor set (the repository's default sensors, roadmap items 14 and 16)
and `lidar_inertial` on the lidar (roadmap item 13). `gnss` remains for
comparison and for the multi-vehicle missions: their launches run no estimator
and the vehicles share no frame yet (roadmap item 15), so they refuse the
other profiles and say so. `NAVIGATION_SENSOR_PROFILE=stereo_tof` refuses
`lidar_inertial` (no lidar to register), and the visual-inertial profiles
require `CAMERA_PROFILE=stereo_tof`.

| Profile | EKF2 fuses | Heading | Estimator node |
|---|---|---|---|
| `gnss` | IMU, barometer, simulated GNSS position and velocity (the default height reference), the simulation heading source's attitude through external vision (`EKF2_EV_CTRL 8`) | the simulator's true attitude with a wandering bias and noise (`simulation_heading_source_node`, `ENABLE_SIMULATION_HEADING_SOURCE`) | not run |
| `gnss_shadow` | as `gnss` | as `gnss` | run, publishes its estimate to the diagnostic topic only; the mission check compares it with the true pose |
| `lidar_inertial` (default on the lidar) | IMU and the estimator's odometry: position, height (`EKF2_HGT_REF 3`) and yaw (`EKF2_EV_CTRL 11`, no velocity); `EKF2_GPS_CTRL 0`, `EKF2_MAG_TYPE 5` | the estimator's | run, publishes `VehicleOdometry` to `/fmu/in/vehicle_visual_odometry`; the heading source is forced off |
| `visual_inertial_shadow` | as `gnss` | as `gnss` | the visual-inertial estimator runs inside the stereo process and publishes its estimate to the diagnostic topic only; the mission check compares it with the true pose |
| `visual_inertial` (default on the stereo set) | IMU and the visual-inertial estimator's odometry: position, height (`EKF2_HGT_REF 3`) and yaw (`EKF2_EV_CTRL 11`, no velocity), with a fixed noise (`EKF2_EV_NOISE_MD 1`, 0.3 m, 0.05 rad); `EKF2_GPS_CTRL 0`, `EKF2_MAG_TYPE 5` | the estimator's | run inside the stereo process, publishes `VehicleOdometry` to `/fmu/in/vehicle_visual_odometry` every 40 ms |
| `hybrid` | as `visual_inertial` | the estimator's | the visual-inertial estimator with the satellite fixes read through the autopilot's adapter from the topic `gnss_topic` names (the simulation's fault relay on the open sky), each fix one measurement of trust (K56), fused as an absolute position while trusted |

On the lidar set with the camera block mounted
(`CAMERA_PROFILE=stereo_tof NAVIGATION_SENSOR_PROFILE=lidar` on the
`lidar_inertial` profile: the set `axis` of `tools/world_series.sh`, for the
worlds with tunnels) the visual-inertial estimator runs beside the
lidar-inertial one without feeding the autopilot: the source of an axis the
scans do not observe (specification K129). The block's node also relays the
vehicle's magnetometer, and the lidar-inertial estimator takes its field as
the outside heading of its registration (specification K133).

The autopilot fuses no magnetometer in any profile (`EKF2_MAG_TYPE 5`): its
own fusion of the simulated one sat five to six degrees off. The stereo
estimate reads the sensor itself, which holds the field's direction to 0.03
degrees (r2842, r2843), as a prior on its yaw on `visual_inertial` and
`hybrid` (K60, `magnetic_heading`); the lidar's heading is its registration's.
In `lidar_inertial` and `visual_inertial` nothing the autopilot fuses comes
from the simulator's truth. `scripts/px4_parameter_runtime.sh` streams the
parameters and shows the four the mission check reads back.

## The Lidar-Inertial Estimator

`lidar_inertial_odometry_node` (`src/lidar_inertial_odometry_node.cpp`) is
the ROS shell around `LidarInertialOdometry`
(`include/drone_city_nav/lidar_inertial_odometry.hpp`, the localization
layer, which depends on Eigen only and on nothing of the planner or the
obstacle memory; `tests/test_navigation_dependency_contract.py` holds that).

Inputs: `/lidar_3d/points` (the 360 x 181 scan at 10 Hz, stamped on the
simulation clock) and `/fmu/out/sensor_combined` (the IMU at 110 Hz on the
transport's clock), with `/fmu/out/timesync_status` for the clock mapping
(`Px4RosTimeMapper`, the same resolution the obstacle memory applies to the
autopilot's position stamps), and `/fmu/out/vehicle_attitude`, the autopilot's
attitude, as the outside level of the registration (K45, below). The lidar
extrinsic is the mounting the obstacle memory projects with.

Per scan:

1. the IMU is integrated from the last registered scan to this scan's stamp
   (gravity, the gyroscope's and the accelerometer's bias as states, the
   accelerometer at rest for the initial level); the stretch after the last sample before the stamp
   is integrated with the sample that spans it;
2. the scan is read to the sensor's whole 35 m (read to 30 m, the ends of a
   55 m street were not in the scan, the registration had no measurement
   along it, and the estimate slid 0.06 to 0.35 m there and once 2.0 m,
   r461) and thinned to one point per 0.4 m cell and coarser until it holds
   at most 4000 points, so the submap keeps no holes;
3. point-to-plane Gauss-Newton registration against a sliding submap of
   the last 40 keyframes in a voxel hash, normals fitted over two rings,
   the IMU pose as the starting guess, a robust width of 0.2 m; a failed
   registration is retried from the last registered pose with the
   correspondence widened three times, and until one registers the
   position holds there while the attitude follows the gyroscope;
4. the registered position updates position and velocity in a Kalman step:
   the IMU's motion is the prior with white acceleration noise, the
   registration the measurement, its variance from the registration's
   information along each translational axis floored at 3.2 cm. An axis
   with under 0.005 of information per matched point is degenerate and
   carries no measurement (a bare straight tunnel reads 0.000 to 0.003
   along its own axis; a sloped one, whose axis the barometer's prior
   observes through its vertical part, 0.008 to 0.014). Such an axis rides
   the IMU with two aids (specification K70). The propagation takes off the
   accelerometer's bias, which the estimator learns as it learns the
   gyroscope's: a share (`accelerometer_bias_gain`, 0.005 a scan) of the
   velocity the scans take back over a scan interval along the axes they
   observe, turned into the body. And the rotors' drag is the axis's
   velocity: the accelerometer's mean reading across the rotor axis, less
   an offset learned while every axis is observed, over `rotor_drag_1ps`
   (0.104 1/s) is fused along the degenerate axis in a Kalman step a scan,
   so the velocity the axis entered with and the accelerometer's error do
   not stay in it (r3916's record: forty seconds leave the velocity 0.46
   m/s off at the median on the IMU, 0.21 with the drag;
   `tools/lio/dead_reckoning.py`, `tools/lio/drag_dead_reckoning.py`). The
   IMU alone, no drag fused, carries a degenerate axis for at most
   `maximum_degenerate_dead_reckoning_s` (10 s) of scans in a row, after
   which the estimate is unhealthy until a scan observes every axis or
   takes the drag (99.5 m off after 43 s of a straight tunnel, r3176). Two
   more hold a carried axis since 2026-12-10. A scan after one that left
   an axis to the IMU takes no outside level across that axis: the
   autopilot's level rests on the velocity this estimate gives it, so
   along that axis it follows the estimate's own error (r5112: 1 to 2.4
   degrees off along a sloped tunnel, the estimate 5 m/s slow and 80 m
   behind in 18 s; `tools/lio/carried_axis_truth.py`), and the scans hold
   that level against the map laid while every axis was observed. About
   the axis the outside level is taken, since 2026-12-13: a tunnel is
   nearly the same turned about its axis, and left to the scans the level
   turned 0.9 to 2.2 degrees about it within eight seconds, the leak went
   into the accelerometer's bias and a turn of the heading laid the bias
   along the unobserved axis (r5191: 1.2 to 1.7 m of slide;
   `tools/lio/replay_level.py`). And a degenerate axis that
   climbs takes the barometer's height along itself, a Kalman step a
   direction with a deviation of 0.5 m at the slope's ratio (a metre along
   a slope of one in eight is 0.125 m of height), against an offset of the
   pose's height learned at the height prior's share while every axis is
   observed: the barometer's change of height stayed within 0.1 m of the
   truth's at a stand and 0.4 m at 5 m/s. Replayed with the closure acting
   (`tools/lio/closure_replay_error.py`), r5112's record ends 4.8 m off at
   the most where the flight's estimator ran 80.1 m, r5004's stand of 107 s
   3.9 m against 8.3 (the 95th percentile 0.59 against 5.43), and the
   records that carry no such axis come out the same. A level tunnel's
   axis is still the drag's alone (r4254's 6 m) on a vehicle that carries
   the lidar set alone. Where the camera block is mounted beside the lidar
   (specification K129, since 2026-12-20) the stack's visual-inertial
   estimator runs beside this one, gives the autopilot nothing, and its
   velocity of the body is taken along the degenerate axis in the drag's
   place: the latest reading no older than 0.3 s, the drag's Kalman step
   with a deviation of 0.2 m/s. The pair's velocity along such an axis
   stood within 0.11 m/s at the median and 0.13 to 0.41 m/s at the 95th
   percentile on seven stretches of the finals world's tunnels, and a
   record replayed with it slides 0.23 m at the most along the axis where
   the drag's slid 1.44 m (r5623 to r5625; `tools/lio/axis_replays.sh`
   with `AXIS_VELOCITY=true`, `tools/lio/replay_axis_stretches.py`). An
   axis
   whose registered position lies more than five standard deviations of
   the prior and the measurement from the prior is gated for that scan;
5. a keyframe is inserted every 0.5 m or 0.17 rad at the registered
   position along the observed axes, so the submap follows what the scans
   saw and not the filter's blend with the IMU.

Scans wait for the IMU up to their own stamp and keep their order; the
subscription queues hold 100 IMU samples and 3 scans, because a
registration takes 16 to 20 ms at p50 and 30 to 39 ms at p95 on the workstation (4736b07e; 40 to 80 ms before the technical-debt goal's part 7) and
longer at times. The published odometry carries the scan's stamp mapped
into the autopilot's synchronised clock, the position and velocity
variances from the filter and the orientation variance from the
registration's rotational information; a scan that did not register is
not published, so the autopilot sees no estimate rather than a wrong one.

The parameters are in `config/urban_mvp.yaml` under
`lidar_inertial_odometry_node`, each with the measurement that set it.
The thresholds of the filter were set by replaying the estimator offline
over the lidar and IMU recorded on seven flights, three times each with
the IMU delivered 0, 4 and 8 ms early, against the true pose; the flights
confirmed them.

## Initialisation And Frames

The declared initial pose is the scenario's start: the autopilot's local
origin and the start heading (`initial_heading_rad`, set by the launch file
from the scenario's `yaw_rad`). The estimator starts at the origin of the
NED frame with that heading and the level the accelerometer shows at rest,
and its odometry is published in `POSE_FRAME_NED`. Nothing is taken from
the simulator's truth. The goal capture and every map-frame consumer read the autopilot's local position through the
scenario's fixed NED to map transform, unchanged from the GNSS profile.

The autopilot aligns its estimator to the odometry at start, which resets
its position by centimetres; the controller measures each reset's shift on
the published estimate and treats a shift within 0.33 m as the same frame.
A larger shift, which a restart of the external-vision fusion produces
(0.8 to 2.3 m on r389, r393 and r398, before the queues were deepened),
closes the navigation for the flight.

## The Level (K45)

The registration gives the state its whole rotation, and the submap is built
at the registered poses: nothing after the levelling at rest tied roll and
pitch to gravity, so a registration's rotational error entered the next
keyframe, every later scan registered level to the tilted map, and the
estimate's height slid with the horizontal travel (the error grows as a
tilted plane: `dz = a dx + b dy` with R2 0.71 to 0.75 in the worst flights of
2026-10, tilts of 0.4 degrees, heights 0.75 to 0.85 m off over a flight;
`tools/vertical_error.py`). The flight's level itself came from the two to
nine IMU samples that happened to precede the first scan. Since 2026-10-25
(the root goal of 2026-10-24, part 1): the autopilot's attitude is priced in
every point-to-plane solve as a prior on roll and pitch, at one times the
points' own information about each horizontal axis (`tilt_prior_share`; the
heading stays the registration's); the estimator levels itself on half a
second of rest (`minimum_rest_samples`, 50) before its first scan; and the
gravity it propagates with is the IMU's own at rest (the world's 9.8 against
the constant's 9.80665). On the replays an IMU mount error of 0.4 degrees
seeded a height 0.35 to 0.53 m off without the prior and within 0.17 m with
it (`tools/lio/replay_lio.cpp`: `tiltshare=`, `truth=`, `attitude=`,
`misalign=`); in flight r2128 ran within -0.11 to +0.05 m over 392 m and
its replay with the recorded attitude agreed. The autopilot's attitude is
within 0.13 degrees of the truth with no time offset (r2127).

Level, the map still walked in height: +0.18 to +0.57 m over the ten flights
r2130 to r2144, a centimetre a keyframe with no tilt (the odometry's random
walk in z, which nothing in the registration observes). The vehicle's
barometer anchors it: on the lidar profile the launch bridges the simulated
barometer beside the lidar cloud (`sensor_profile.lidar_barometer_bridge`;
with cameras the image source relays it), the node reads
`/barometer/air_pressure` as the camera estimator does (12.013 Pa a metre),
and the estimator smooths it (0.04 a sample, half a second), takes the rest's
mean as the datum and prices the height in every point-to-plane solve at a
fiftieth of the points' own information about z (`height_prior_share`): the
map relaxes to the barometer over some five seconds and takes a fiftieth of
its smoothed noise a keyframe. The two priors go together: without the level
the solve meets a height by tilting the body (3 to 9 degrees in the unit
test). The replay takes the record's `baro=` and `heightshare=`. within -0.21 to +0.22 m over the ten lidar flights of the acceptance (r2156 to r2160 and r2168 to r2172: a standard deviation of 0.046 m, the 99th percentile +0.13 m, no sample beyond 0.25 m); r2145, the first flight with the height prior, ran -0.09 to +0.15 m, and its record replayed at shares 0, 0.02 and 0.05 of the height prior gives -0.18 to +0.12, -0.12 to +0.13 and -0.08 to +0.15 m
The cost is three diagonal and three gradient entries an iteration.

**The outside heading** (specification K133; the owner's permission of
2026-12-22). Nothing but the registration held the heading: it walked half a
degree to a degree in ten to fifteen minutes of the finals world's tunnels
(a quarter of a degree in six seconds on a climb of 8 m to another level
taken while turning, every scan informative), and the place followed it by
the way flown after, 1.0 to 1.6 m at the 95th percentile on three records
(r5623 to r5625). No parameter of the map or of the registration holds it
(93 replays of one-key variants read 0.27 to 2.09 m, a keyframe a metre
apart shifts the walk and a fifth of the draws still stand over a metre),
the walls' own direction differs from place to place by a degree, and the
stereo estimator's heading stands 1 to 12 degrees off on the same records.
Where the launch names the magnetometer's topic (`magnetic_field_topic`:
the lidar set with the camera block mounted, whose node relays the field)
the estimator reads the field as the stereo estimator does (K60): its
horizontal direction through the pose's attitude, against the mean
direction while the pose rests where the first reading found it after a
registered scan; what the direction stands turned by is what the pose's
heading is off by, and the heading less that turn is priced in every
point-to-plane solve at a five-hundredth of the points' own information
about the turn (`heading_prior_share`). A field older than 50 ms at the scan, or
turned over 20 degrees from its rest's (a disturbed field), is left out
reading by reading. A lidar set without the block hears no field and its
heading is the registration's as before. The replay takes the record's
`mag=` and `headingshare=`. On the five tunnel flights flown before the
rule (r5626 to r5630, the field as the stereo node logged it twice a
second) the field's direction by the true attitude stays within 0.08
degree over a flight, and the place with each step of the estimate turned
back by the reading stands within 0.84 m at the 95th percentile in all
five, where r5627 flew 1.39 m. The share is measured on three records of
that route that carry the field (r5727 to r5729, replayed with the source
and the closure): the estimator turns the field through its own attitude,
and with the field dipping 63 degrees an error of the level of 0.1 degree
reads as 0.2 of heading, so a fiftieth, the height's share, copied the
level into the heading (0.89, 1.03 and 1.25 m of place at the 95th
percentile; 0.31, 1.15 and 0.62 with no field), and a five-hundredth
averages it over the flight's turns: 0.67, 0.71 and 0.57 m, and 0.27 to
0.94 m over the same replays with the scan's points or the keyframes' step
changed a little (fifteen in all, none over a metre; with no field six of
the fifteen are, 0.31 to 1.57 m; a thousandth leaves two over, a
two-hundredth one). Flown on `301713a3` (r5730 to r5734), no contact and no
false closure: the two surveys of the finals world read 0.12 and 0.26 m at
the 95th percentile where the two before the prior read 0.78 and 0.92, the
three flights to the goal 0.46, 0.99 and 1.33 m. The field's heading is as
good as the level it is turned by: 0.15 to 0.21 degree off at the median
for the estimate, the autopilot's attitude no better, so 0.3 to 0.5 degree
of heading at the 95th percentile over 50 s where the true level gives 0.06
to 0.08 (`tools/lio/field_level.py`); a flight of a kilometre through the
tunnels is still within a metre of the truth or not by the draw (the
register). The record the prior was built for, r5625, carries no field;
with one emulated from the truth (`tools/lio/emulate_field.py`) it reads
1.07 to 1.98 m against 1.61 and comes under a metre at no share: over the
bare tunnel's stretch it slides up to half a metre along the axis, which no
heading removes, and as much across. In a real tunnel steel turns the field, and
the prior follows what it reads under twenty degrees: the register's row
of the stereo set's prior is this one's too.

## Health

Every scan yields the share of the scan that matched the submap, the
registration residual, the information along the weakest translational
axis per matched point, the count of degenerate and gated axes, the
correction along the track and the accelerometer's bias it holds; the node
logs them once a second
(`LIDAR_INERTIAL_ODOMETRY`) and publishes the estimate's pose to
`/drone_city_nav/lidar_inertial_odometry/pose` with the frame `map` or
`map_unhealthy`, its orientation the estimate's whole (the body forward-left-up;
the thermal core's reading turns its bearings with it, K49). An unhealthy scan (matched share under 0.3 and fewer than 200 matched
points, K51; residual over 0.5 m; or no convergence) is not published to the
autopilot. Without
odometry for 200 ms the autopilot's external-vision fusion stops, and after
`EKF2_NOAID_TOUT` (5 s) of dead reckoning it withdraws its horizontal
estimate: the local position arrives at the stack with `xy_valid` false,
the controller revokes execution on the stale pose and the offboard node
holds. No new latch and no restriction of motion is added for this; the
chain is the pose-age contour that exists for every profile
(`maximum_pose_age_ms`, `production_mppi_node_planning_tick.cpp`), and the
link from the withdrawn estimate to an invalid position is pinned by
`px4_autopilot_adapter_test.cpp`.

## Measurement

The mission check ([testing.md](testing.md)) reports on every flight:

- the position estimate against the true pose (cross-track p95 and
  along-track offset), the same check as on the GNSS profile;
- the lidar-inertial estimate against the true pose, from the estimate the
  node published (`lio_estimate.csv`,
  `scripts/capture_lidar_inertial_estimate.py`);
- `localization profile`: on `lidar_inertial`, `EKF2_GPS_CTRL 0`,
  `EKF2_MAG_TYPE 5`, `EKF2_EV_CTRL 11` and `EKF2_HGT_REF 3` shown in the
  autopilot log, no `simulation_heading_source_node` in the ROS log, and the
  odometry published at 5 Hz or more over the flight;
- `lidar-inertial estimator health`: the matched share, residual and
  weakest-axis information at p50 and their worst, and the scans that left
  the autopilot without an estimate, which must be none in a clean flight.

Measured on the urban point-to-point mission with the 3D lidar and no
static map, the r430 to r434 series on commit 5a113bc5 (the acceptance
series in `docs/roadmap.md`): the autopilot's estimate 0.15 to 0.22 m from
the true pose across the track at p95, the estimator's own 0.06 to 0.17 m,
no crash, 2.57 to 2.97 m/s, the estimator at 0.5 cores at p50 and 59 MiB
([resource_budget.md](resource_budget.md)). The GNSS profile measured 0.19
to 0.25 m over r340 to r356. Along the track the check's own resolution is
its 0.02 s alignment grid and the pose age at the tick: the GNSS flights
read -0.013 to +0.022 s and the lidar-inertial ones -0.029 to +0.013 s
(r415 to r434),
while the autopilot's position and the odometry it fuses agree to 5 ms in
every flight.

Known limits, measured: the flights that failed while the estimator was
being set (r386, r387, r399) all lost the track along the corridor at
x 30 to 62, y -15, where the walls leave the corridor's axis with 0.002
to 0.05 of information per point and the IMU carries it; the estimate
drifts 0.08 to 0.22 m there on the accepted flights. Loop closure is not
implemented: over the 400 m mission the drift does not grow with the
flight's length (the error at the goal, 0.1 to 0.2 m, is the corridor's,
not the distance's), so it stays the next line of roadmap item 13.

## The Visual-Inertial Estimator

Roadmap item 16. `VisualInertialOdometry`
(`include/drone_city_nav/visual_inertial_odometry.hpp`, the localization
layer) is a stereo multi-state constraint Kalman filter. It reads Eigen and
nothing else: `tests/test_navigation_dependency_contract.py` holds every
system include of its header and source to the standard library and Eigen, so
the filter is replayed offline (`tools/vio`, the records in `log/tools/vio`) and carries no image library
and no middleware. The images are followed outside it, by
`StereoFeatureTracker` (`src/stereo_feature_tracker.cpp`, OpenCV behind its
implementation), and reach the filter as normalized coordinates under stable
ids.

The state is the body pose, velocity and the two IMU biases with a sliding
window of twelve cloned body poses, one per frame; no point is a state. The
IMU propagates state and covariance between frames. A feature is used once,
when its track ends or reaches the pose about to leave the window: it is
triangulated from all its stereo observations, its residuals are projected
onto the left null space of its own Jacobian, gated by chi-square, stacked,
compressed by QR and applied in one Kalman step. Jacobians and the transition
are evaluated at first estimates: the heading and the position of the whole
scene, which no camera observes, are never learned from features, and the
filter does not report a certainty it does not have (unit test).

The tracker follows corners of the left image from frame to frame and into
the right image of the same frame: pyramidal Lucas-Kanade both ways (a track
survives when the way back ends within a pixel of where it started), started
from the positions the gyroscope predicts (a turn of ten degrees between
frames moves a corner sixty pixels), an epipolar RANSAC between frames, and
the row between the rectified cameras. New corners fill a grid, up to 200.

It follows the frame's texture, not its grey level: the frame smoothed over
a pixel less its mean over some 32 pixels (taken on a frame an eighth the
size). The vehicle's own light (roadmap item 17) moves with the cameras, so
a surface brightens as the vehicle nears it, the light's falloff sweeps the
scene and the gain scales the frame; following the grey level, the filter
gated twice the features and drifted twice as far per 100 m with the light
on (r775 against r774), and dark flights ended 2.1 to 2.3 m from their goal
in truth. Replayed on two recorded flights (the pair recorded after the gain,
as the estimator receives it; the recorder is now `tools/vio/record_flight.sh`),
the texture ended the estimate 0.22 m from the truth in the dark world against 2.96 m,
and 0.34 m in the lit one against 1.38 m; the first dark flight on it
drifted at most 0.53 m per 100 m (r781).

`visual_inertial_odometry_node` lives in the process that owns the pair's
images (`gazebo_stereo_depth_node` or `stereo_depth_node`, switch
`--visual-inertial-odometry`), so two 1.2 MB frames 7.5 times a second reach
it without a copy. A frame waits for the autopilot's IMU up to its own stamp,
in order. The estimator and the camera perception read the same frames; of
the perception's products the estimator reads the depth cloud alone, for a
map of its own (below), and never the obstacle memory: an estimator that took
its pose from a map built from that pose would hide its own drift.

What the recorded flights set (`tools/vio`, records in `log/tools/vio`: a recorder of every frame,
both IMU streams and the true pose on one clock; a replay of the tracker and
the filter; reports by manoeuvre):

- the frame stamp leads the IMU's clock by 4 ms: the share of gated features
  over a sweep of the offset has its minimum at +4.1 ms (r547) and +3.8 ms
  (r550) and doubles 10 ms either side (`frame_stamp_offset_s`);
- the estimator runs at the matcher's 7.5 Hz: every second frame (3.75 Hz)
  flies the same record as well, so the pair is not rendered at 15 or 30 Hz,
  which costs the simulation its real time;
- the accelerometer's noise density is 0.2 m/s^2/sqrt(Hz), not the sensor's
  0.02: a tilt error of 0.2 degrees leaks 0.03 m/s^2 of gravity, and with 0.02
  the filter refused a quarter of the features and measured every
  displacement 1.6 percent short;
- the gyroscope's is its own, 1.0e-4 rad/s/sqrt(Hz), with a bias walk of
  2.0e-6 and the initial bias known to its scatter at rest: between frames the
  heading is the gyroscope's, and told a gyroscope ten times noisier the
  filter let every update's noise walk the heading 2 to 4 degrees over a
  flight, 1.6 to 2.1 m at a goal 62 m away; with its own noise the heading
  ends within a degree and the position 0.25 to 0.89 m from the truth on six
  records;
- samples farther apart than 50 ms are a hole in the IMU stream (the
  autopilot's IMU crosses a best-effort transport at 83 to 92 Hz and loses
  bursts when the host stalls): the uncertainty grows over a hole by what the
  vehicle can do, and a point the cloned poses cannot agree on is placed by
  the newest frame's own pair. Without these one 0.52 s hole refused every
  feature for the rest of a flight;
- the time-of-flight ranges are not fused: climbing a shaft a metre from its
  wall the estimate loses 0.09 m over 3.4 m (0.28 m over 3.9 m on the record
  with IMU holes); the vertical was the worst-held axis until 2026-10-25
  (the map's level drifted, K45; below).

Over four seconds, the time a surface stays in view, the estimate loses
0.11 to 0.18 m at the median and 0.25 to 0.45 m at p95, and 0.2 to 0.3
degrees of heading, in every manoeuvre class (hover, shaft, stop and start,
straight, turning flight): inside what the map tolerates.

On `visual_inertial` the node hands the autopilot a pose every 40 ms, the
last frame's estimate carried through the IMU samples received since
(`predicted`): the pair gives a pose 7.5 times a second and the autopilot ends
its external-vision fusion after 200 ms without one, so one late frame would
end it. The autopilot fuses the poses with a fixed noise (0.3 m, 0.05 rad),
not the estimator's variances: an odometry's honest variance of its position
in the world grows without bound, and the autopilot has no other position.
0.3 m is what a frame's update moves the pose by (up to 0.22 m between
consecutive frames); with 0.1 m the autopilot's gate threw the odometry away
after a 0.4 m correction, flew 1.8 s on its IMU alone and reset its position
by 1.19 m, which closed the navigation for good then (r561; a reset up to
3 m is flown on since roadmap item 19).

Health: the estimate is healthy while features corrected it within a second
and the IMU reaches the frame. The node prints once a second the tracked,
offered, used, gated and untriangulated features, the residual in observation
deviations, the standard deviation of the velocity along its least certain
direction, the frame's cost, the IMU's lag and largest gap, and the frames
without a healthy estimate. A hole of seconds in the IMU stream is not
bridged: under a host frozen by another task's disk writes the filter came out
of holes of 1.9 and 3.6 s at 17 m/s, refused every feature afterwards and
published two diverging frames as healthy, and the autopilot, fusing them,
flew both vehicles into walls (r720, r723). Since 2026-09-27 a hole longer
than the unaided timeout leaves the estimate unhealthy for the rest of the
flight, and so does a velocity less certain than 1 m/s along any direction
while it lasts (`maximum_velocity_sigma_mps`; the flying filter holds 0.08
to 0.18): the estimator falls silent, the autopilot ends its external-vision
fusion and its own failsafe lands the vehicle. Since 2026-10-11 (specification
K28) the filter starts again in flight on the stream's first sample after
the hole: on the autopilot's own position, velocity and attitude, which it
carried through the hole on its IMU, at the attitude's own sample on the
IMU's clock, so the autopilot sees no reset and the navigation stays open;
the frames held through the hole are dropped, and the restart's pose is the
filter's fix, healthy from it for the unaided second. Only a hole restarts
it: a filter lost after its dead reckoning stays lost (K13). Flown with the
relay's holes of 2 s at 60 s and 4 s at 120 s (`IMU_FAULTS=holes`): five flights of five on fba5bead (r1340 to r1344) and one on the goal's final commit (r1406, bc7c16a9): every check passed, 1.567 to 1.796 m/s, the truth 0.72 to 1.42 m from the goal, the autopilot reset by 0.009 to 0.043 m at each restart and its own position valid throughout (r1308: the external odometry's gaps were the holes themselves, 2.02 and 4.04 s). The filter's history on the way, fifteen defects from r1257 to r1309, is in the goal's journal. The mission check reports these and the estimate
against the true pose as notes; what the estimate answers for is the
programme's first requirement, checked by the truth: at every goal
acknowledgement the true position is inside the 2.0 m capture radius
([testing.md](testing.md)).

Cost: 0.53 core beside the depth matcher (the stereo process 1.69 to 2.22
cores), a frame 44 to 60 ms at the median and 72 to 82 ms at most, inside the
0.5 to 1.5 cores stage 0 reserved.

### Through A Dark Stretch: Dead Reckoning, The Barometer And The Landing

Roadmap item 17 made the light the pair sees by something that fails, and
the estimator answers in three steps (specification K13 and K19).

**Declared dead reckoning.** Past its 1.0 s unaided timeout the estimator
keeps publishing for 10 s more: a pose sound in every other respect, carried
by the IMU alone and declared as such (`quality` 0 in the odometry the
autopilot receives, `VISUAL_INERTIAL_ODOMETRY_DEAD_RECKONING` in the log).
Silence after one second left the autopilot five seconds before it landed
blind (r789). The height is the weak axis: replayed on a recorded dark
flight with its frames blanked, the IMU alone drifted 0.2 to 0.6 m
horizontally in 5 to 10 s and 2, 8 and 30 m vertically in 5, 10 and 20 s. A
height left out of the message dropped the whole position from the
autopilot's fusion, which takes it only when every axis is finite (r791); a
height frozen in the message left the filter's own drifting, and it jumped
by metres when the features returned (r792); a height held still inside the
filter was not the vehicle's, which sank 1.4 m in 5 s, and the filter, told
it stood still, bent its attitude and drifted 1.7 m sideways (r793). Through
a dark stretch the filter's height therefore follows the vehicle's
barometer: the simulator's air pressure, relayed by the image source and
smoothed over half a second, moves the height the features last gave, as a
pseudo-measurement of 0.3 m. The vertical error then stays where it was
when the light went (0.7 to 0.9 m over the severe flights of r794).

**The barometer in the light too (K58).** The features measure the height
against what they triangulated from the same drifting pose, so under the
imperfections profile the accelerometer's bias walk drifted the height
1.2 m in 250 s and r2721, holding 0.8 m lower than it stood, climbed a rotor
into an eave. Since 2026-11-02 the barometer's height since the declared
pose is a prior on every frame (a pseudo-measurement of 0.5 m, the zero
taken at the initialisation and at every reinitialisation), the lidar's K45
for the stereo set: the vertical error's p95 over the profile set 0.22 to
0.79 m against 0.72 to 1.47 before.

**Lost for the flight.** When the ten seconds are spent the estimator falls
silent and stays silent, as after an IMU hole it could not bridge: r820 lay
landed in the dark while its unpublished state drifted 35 m, came back
healthy on seven features when the light returned for a second, and the
autopilot reset onto it and flew the vehicle into the platform.

**The landing.** In flight the dead reckoning is worse than its replay: the
vehicle, holding the position the estimate names, moves with the estimate's
error, 0.2 to 0.6 m/s in truth from the first seconds (the aided velocity is
known to 0.05 to 0.13 m/s along its weakest axis, and a tilt error of a
few tenths of a degree adds 0.03 to 0.07 m/s^2). Holding through the ten
seconds and then landing blind by the autopilot's failsafe, three of nine
flights with the light gone met a wall that stood 2.4 to 3.5 m away when the
light went (r856, r878, r879). So once the estimator has dead reckoned for
3 s, the fourth second of the dark that judges the carried light
(specification K12), `mppi_offboard_node` descends the vehicle level,
holding no horizontal position (`DEAD_RECKONING_LANDING`,
`dead_reckoning_landing.hpp`), and when the estimator sees again before the
vehicle is down the ordinary setpoints return. The autopilot's own landing
mode was flown first and rejected: it holds the dead-reckoned position, its
land detector never fired on an estimate that went on "descending", and r881
tipped over on the ground 8.6 s after it touched down. The descent is
commanded at 0.5 m/s: at 0.7, on a vertical velocity the autopilot also dead
reckons, the vehicle touched down at 0.61 to 0.86 m/s and once at 1.04, past
the 1 m/s of a landing (r938). Under the severe failure, whose dark
stretches end half a second to a second and a half after the descent begins,
the vehicle loses some height per stretch and flies on.

**The rotors' drag.** The descent alone still met a structure half a metre
away (r932), so the drift itself was taken on (specification K21). A
multirotor's accelerometer does not read its acceleration across the rotor
axis: it reads the rotors' drag, the body's velocity there times a
coefficient, whatever the attitude's error. On the recorded flights r575 and
r576 the reading follows the true body velocity at 0.105 to 0.109 1/s forward
and sideways, correlation 0.96, residual 0.036 m/s^2. The filter fuses the
mean reading since the last frame, every frame, as that velocity plus the
accelerometer's bias, deviation 0.05 m/s^2 (`rotor_drag_1ps`,
`fuseRotorDrag`). A reading beyond 0.5 m/s^2 (4.2 m/s) is the drag of a fast
flight when it agrees with the estimate's own velocity, and is read with the
coefficient and the deviation measured over 9 m/s, 0.109 1/s and 0.26 m/s^2
(`fast_rotor_drag_1ps`, specification K101): left out, the velocity over the
open sky at 13 m/s with no satellite fix was the pair's alone, and the
estimate stood 15 to 21 m off after 240 m in four flights of five. Any other
such reading (the ground under a landed body, a collision) is left out. The drag is the centre of mass's, and the
accelerometer stands 0.048 m under it and 0.018 m behind it (the lidar's mass): while the attitude swings, the
angular acceleration across that lever reads at the accelerometer as an acceleration across the rotor axis, 0.22
m/s^2 through a swing of the pitch of 20 degrees at 1.2 s against 0.03 in level flight, and the weighing of the
readings beyond 0.5 m/s^2 made a velocity 0.9 to 1.7 m/s slow of it; the lever's share is taken out of the reading
before it is fused (`accelerometer_from_mass_centre_frd_m`, specification K103, `tools/drag_lever.py`). Replayed on the recorded flights r779 and r795 with their
frames blanked, the horizontal drift through 10 s of dark fell from 1.0 to
5.3 m to 0.5 to 1.1 m, and the lit replays end 0.74 and 0.44 m from the truth
against 0.52 and 2.18 m. With a velocity that is right, a landed vehicle in
the dark is consistent with the handful of points the tracker follows in the
imager's noise: r933 came back healthy on six of them half a second after it
touched down, took off blind and was destroyed. A frame under 20 features
aids nothing (`minimum_frame_features`; a lit frame tracks 50 to 200). On the
acceptance flights with the light gone the vehicle moved 0.63 to 0.95 m from
where the dead reckoning began to the ground, 6.4 to 7.9 s later, and touched
down at 0.51 to 0.59 m/s (r939 to r943).

What this does not cover is in [`technical_debt.md`](technical_debt.md): a
wall within that metre when the light goes, no floor within a few metres
below, and a dark stretch in the estimator's first seconds on the pad.

**The void (roadmap item 31, specification K46).** A black frame under a
light its driver reads sound is not a loss of sight but a measurement of
emptiness to the light's reach: the stereo node judges a frame a void frame
when its raw brightness is under 46 levels at the 95th percentile (what a
surface of the location's mean albedo gives from beyond the pair's confident
depth; the darkest location surface at the depth gives 52), the pair's hits
within the confident depth cover under 1 percent of the frame, and no
surface of the time-of-flight ring lies in the camera's field; it publishes
the confident depth on `/stereo_depth/void_range` (NaN otherwise). The
estimator (`visual_inertial_void.hpp`) enters the void with such a frame:
past its unaided second it is in the void, not dead reckoning: the height
held and the drag fused as on dead reckoning, the pose given to the autopilot
as a sound one (`quality` 100, so that the offboard's descent of K19 is not
due; `VISUAL_INERTIAL_ODOMETRY_VOID` in the log), the ten seconds of K13 not
spent (the budget counts the unaided time less the void's), the void left by
the next update or, with the witness gone (a failed light), by dead
reckoning from that moment with its whole budget. The planner lifts the
braking contract's frame range to the void range, and the vehicle crosses
the void at the speed the confident depth admits, 1.8 m/s. Measured on the crossings of 2026-10-25 (K47): through the void the camera estimator's horizontal error grows by 0.01 to 0.06 m/s at 1.8 m/s, 0.7 to 3.6 percent of the distance flown (eight crossings of 16 to 31 s and 29 to 53 m, r2180 to r2187), the estimate's speed 1 to 3.5 percent above the truth's along the track, the height within 0.6 m on the barometer; the published horizontal sigma after 25 to 31 s is 2.3 to 3.2 m and the error at the void's end 0.2 to 0.97 of it. The drift was the drag model's velocity: with K21's 0.106 1/s the estimate ran 8 to 13 percent fast and drifted 0.13 to 0.23 m/s, 8 to 14 percent of the distance, 2.8 sigma on one crossing (r2175 to r2178); re-fitted on those crossings to 0.118 the drift fell tenfold. The east wall's features take the estimate back within 2 m before the wall's goal is acknowledged; the memory maps the wall where the estimate stood (1 to 25 phantom voxels in the wall's band of five crossings, 0.0 to 0.5 percent of the hall's occupied voxels), and the map registration never applies at 14 m.
Accepted on 2026-10-25: the wall's goal eight times (r2180 to r2187, 0.24 to 1.59 m by the truth), the hall's middle three times on dead reckoning alone (r2188 to r2190, 0.65 to 1.21 m against the allowance of 5.6 to 6.6 m), no contact, no hold through the void, no descent; the lidar cannot start in the hall (its estimator matches 0.18 of its first scan, under its 0.3 line) and was not flown.

### The Satellite Signal On The Hybrid Profile (Roadmap Item 39)

On `hybrid` the estimator owns the autopilot's truth as on `visual_inertial`
and reads the satellite fixes too (`src/visual_inertial_gnss_input.cpp`): the
fix's frame is aligned on the pad (the origin the mean of the first 30 fixes,
flat earth), and every fix is read against the estimator's prediction at the
fix's moment for one measurement of trust (`include/drone_city_nav/gnss_trust.hpp`,
specification K56): the position and velocity residuals normalised by both
uncertainties together, the fix's agreement with itself (its velocity against
the difference of its positions), the step of its position and the step of
its clock (back, frozen or leaping). A fix agrees when every reading stands
inside its gate; the signal is trusted once the agreement has lasted the
window (5 s) and not for one fix less; a disagreeing fix ends the trust at
once, as does half a second without a fix (the outage is read from the IMU
stream on the fixes' arrival clock, since a fix comes through the relay later
than the IMU's sample of the same moment); the trust returns when the
agreement has lasted the window again. Nothing is remembered beyond the
window (I3). While trusted the fix is fused as an absolute position with the
receiver's own sigma, floored at 0.5 m. The gates are measured
(`urban_mvp.yaml`, the source in its comment; `tools/gnss_gates.py` over the
honest flights r2626 to r2628): position residual normalised 0.70, velocity
residual normalised 1.26, the fix's disagreement with itself 2.0 m/s, the
position's step 0.16 m, the clock's step 0.072 s.

The estimator's own drift while no fix is fused is part of the measurement:
its filter believes itself to 0.06 m while the stereo set alone drifts 1.1 to
3.8 percent of the path on the open sky (r2634 to r2636), so the normalisation
of the position residual lends it 4 percent of the path since the last fused
fix, and the first fix fused after such a stretch inflates the translation of
the filter's whole window — the position and every clone's together — by that
allowance before the update, so that the fix pulls the estimate as far as the
drift allows (a shift of the position alone was undone by the next frame's
features). Without the allowance an honest fix after a 90 s outage stood 2.7 m
from the drifted estimate, 1.0 normalised, and the trust never returned
(r2645); without the inflation the trust flapped once a minute after the
outage (r2648, r2650). A fix back at an offset is rejected until that drift
could explain it (r2661: 50 m rejected for 525 s and 700 m of flight, then
taken back — the limit of one measurement without a second absolute source,
roadmap item 39 stage 4). The reaction time, replayed over recorded readings
by the production law (`gnss_trust_replay`): lost on the next reading, back
5.2 to 5.6 s after a fault ends. The cave profiles name no topic and pay
nothing. The log line `GNSS_TRUST` (1 Hz, with `drift_m`) and `GNSS_TRUST
changed` carry the readings and the changes; the mission check reports them
and, under `GNSS_FAULTS`, holds each fault's window to the loss and the
return of the trust (F22).

Measured on the open sky, 1.6 km at 1.5 m/s: with the honest signal the
estimate is 0.6 to 0.7 m from the truth at p50 (the signal's own noise, eph
0.9 m) and 3.5 m at most, every goal within 1.5 m of the truth over twelve
flights; the visual-inertial estimator alone drifts 1.1 to 3.8 percent of the
path (20 to 47 m) and up to 8.6 m in height (r2634 to r2636), the measurement
roadmap item 40 repairs; the estimator's frame costs the same on both
(53.7 against 53.2 ms at the median).

### Relocalization Against Its Own Map (Visual-Inertial SLAM)

Roadmap item 19 flew the mission out and back and measured the drift of a
doubled path: 0.40 to 4.10 m at the end of 854 to 1467 m on eighteen camera
flights, and r689 flew into the launch platform with the estimate 4.07 m off.
Where the vehicle returns to ground it has seen, the drift is now bounded by
registering the depth against a map the estimator keeps.

The map is the lidar-inertial estimator's: cells of points with a plane fitted
through each and a point-to-plane registration against them, moved into one
component with two consumers (`PointPlaneMap3D`,
`include/drone_city_nav/point_plane_map_3d.hpp`; the lidar replays are
byte-identical after the move). The camera estimator thins the depth cloud to
surfaces within 6 m in 0.4 m cells, at most 3000 points, and lays it into the
map by its corrected pose; every 0.5 s it registers the current depth against
the cells laid more than 20 s before, never against what it has just laid,
which carries the drift of the pose it was laid from. A registration counts
when most of the depth matched old cells (0.3 and at least 150 points), the
fit is tight (0.25 m) and an axis carries information per point above the
lidar estimator's floor.

The correction is an offset from the filter's frame to the map's, kept
outside the filter: the filter's position is certain to a few centimetres
while its drift is metres (clone deviation 0.05 m against innovations of 0.4
to 1.0 m on r691), and a Kalman step against it passed only innovations under
half a metre. A registration moves the target offset by a fifth of what it
measured along the axes it observes, by at most 0.1 m, within 1.5 m of its
prior; where the depth fixes the heading with the translation left free, the
target heading moves by a fifth too, by at most 0.2 degrees, within 5
degrees. The offset the autopilot and the navigation receive follows the
target at 0.2 m/s and 1 degree per second, turned about the vehicle: the
autopilot's fusion of the external position takes motion and may refuse a
jump. At a half of the measurement per registration the target moved 0.2 to
0.35 m and half a degree between registrations a second apart (r709), where
the drift it corrects accrues millimetres per second.

Measured on the acceptance of 2026-09-27 (bf92e952, r721 to r726): the error
at the end of 1014 to 1141 m is 0.20 to 0.68 m, the true position at the start
0.40 to 1.06 m, and the heading's drift is taken back to about zero; the frame
costs 53 ms at the median (54 before), the stereo process 0.1 to 0.2 more
cores and 90 MB of map. A first pass through new ground drifts as before, 0.1
to 0.4 percent of the path: nothing old lies there to register against. The
lidar estimator is unchanged: its own submap bounds it, 0.15 to 0.30 m at the
end of the doubled path (r727 to r731).

Along the way the registration reads nothing of the heading's accumulated
drift (roadmap item 40, measured 2026-11-01, specification K57): on six Urban
flights read without acting (`map_registration: measure`, `MAP_REGISTRATION`
on a flight) the readings of the acting grade averaged +0.1 to +0.7 degrees
with a scatter of 0.7 to 1.6 against a frame turn of 0.2 to 1.8, correlation
-0.4 to +0.4 — a cell the forward pair sees on a first pass was laid from a
pose carrying nearly the same drift, and only cells laid long ago carry the
difference. The registration lives in `src/stereo_map_registration.cpp` since
then, unchanged in what it does.

### Loop Closure

Roadmap item 41, stages 1 and 2 (specification K92). The registration above
reads the drift against the map within its reach of the estimate; what it
cannot do is know a place again by its look. The estimator keeps a keyframe
every metre of path or fifteen degrees of heading: up to a thousand ORB
features of the left rectified image that have a match in the right one
(descriptor, pixel, the point by the pair's disparity, within 30 m) and the
filter's pose. Nothing else is remembered of a place.

A new keyframe is read against the ten nearest old ones by the estimate
(thirty seconds and thirty metres of path old, within 6.5 m, faced within 45
degrees): the descriptors by the ratio test, the inliers by PnP with RANSAC,
their pose in closed form from the two keyframes' own points, refined on the
image. A closure is one measurement, taken or dropped each time anew:

| Gate | Why |
| --- | --- |
| 25 inliers | below it the pose is not trusted (20 inliers let a closure 4 m off through) |
| the new keyframe's own points against the old one's moved by the pose, within a quarter pixel of disparity | a pose the depth itself denies |
| eight inliers off their common plane | a repeated flat surface answers with a pose shifted along itself by its period: 47 such closures on two recorded surveys, the turn right to a degree, the residual a centimetre, the shift 2.15 or 3.2 to 3.9 m off, every one with all its inliers in one plane |
| roll and pitch within two degrees of the filter's | both are observed by gravity at both keyframes |
| within 1.5 m and five degrees of the estimate (item 40's reach) | the estimate's drift as measured, not as the filter states it (0.07 m after 500 m); a structure repeated 3.6 m along a passage that is not flat answered 3.3 to 4.1 m from the estimate, the right closures within 1.46 m |
| the closures of one keyframe within half a metre of one place | a place that answers from two keyframes is two places that look alike |

A pose graph over the keyframes (four degrees of freedom, a small solver of
our own on Eigen's sparse Cholesky) takes the closure: a node where the
published frame put its keyframe, an edge from the keyframe before as the two
were laid, the closure's edge. Nothing moves before the keyframe the closure
returns to, where the memory already lies; the route since is brought to
agree, and the newest node gives the frame offset the published pose then
follows at the registration's bounded rate (0.2 m/s). The frame sent where the
first keyframe near was laid, the lidar's rule (K116), was flown on the stereo
set and taken off: the estimate's error against the truth doubled and the
later laps were laid no nearer the first (r5180, r5182). The closure moves the
position and leaves the heading: the magnetometer's prior holds the heading
to 0.3 to 0.7 degrees over a flight, a closure reads it no better, and a
graph that took the closures' headings swung the route by a metre.

A keyframe is read on a thread of its own (100 to 180 ms at the median) and
its reading is taken four frames later, the same frame in a flight and in
its replay; `LOOP_CLOSURE=measure` reads without acting, `off` keeps no
keyframe.

On the recorded flights that return, replayed (`tools/replay_variant.sh DIR
closure_act`, the estimate against the truth in the replay's `compare.txt`;
the closures against the truth by `tools/loop_closures.py`):

| Flight | Closures accepted | Wrong | Estimate against the truth as flown: median / 95th percentile / at the return | With the closures |
| --- | --- | --- | --- | --- |
| r4233, Urban survey, 1537 m | 146 | 0 | 1.02 / 1.37 / 1.10 m | 0.18 / 1.34 / 0.01 m |
| r4234, Urban survey, 593 m | 13 | 0 | 0.18 / 0.55 / 0.22 m | 0.18 / 0.63 / 0.02 m |
| r4235, open sky without the satellite signal, 1599 m | 0 | 0 | 2.13 / 6.05 / 2.02 m | the same |

On the long survey the first closure, 1.1 m from the estimate at the 796th
second, moves the frame and the error along the rest of the route falls from
1.1 to 1.3 m to 0.1 to 0.3 m. The error gathered before the first return
(0.7 to 1.0 m over the first 750 m) stays: a closure makes the estimate agree
with its first pass, not with the truth. Over the open sky's loop nothing is
closed: by the truth the vehicle is again within 5 m and 45 degrees of a
pose it held over 13 percent of the route, but the estimate has drifted
4.7 m by then, outside the candidates' radius and the innovation's bound;
and with both widened to 4 percent of the path nothing held (a trial of
2026-11-27 on r4235's bag, not kept: 460 keyframes had candidates) the
descriptors of that ground do not match (9 matches at the median, no inlier
at the median, no closure). Of the returns of the two surveys (again
within 5 m and 45 degrees of a pose held before) 3 of 13 and 2 of 5 are
covered by a closure; the others share under 25 inliers with what was seen.

The replays of those two surveys stood 0.09 to 0.35 m from their flights (the
bag began after the stack's first depth frames, specification K62), and a
difference between two of their replays under that is no measure. On the code
of 2026-11-27 a survey's bag replays its flight to the millimetre, and the
two surveys recorded on it were replayed with the closures off
(`RATE=0.5 tools/replay_variant.sh DIR closure_off`), the flights themselves
flown with them:

| Flight | Closures accepted | Wrong | The replay against the flight, 95th percentile / at most | Without the closures: median / 95th percentile / at the return | As flown, with them |
| --- | --- | --- | --- | --- | --- |
| r4317, Urban survey, 1087 m | 23 | 0 | 0.000 / 0.008 m | 0.33 / 0.94 / 0.15 m | 0.42 / 0.79 / 0.03 m |
| r4319, Urban survey, 798 m | 102 | 0 | 0.000 / 0.009 m | 0.28 / 0.95 / 0.32 m | 0.17 / 0.32 / 0.03 m |

The 95th percentile and the return are better with the closures on both; the
median of the longer one is not (a closure moves the estimate to its first
pass). Their maps carry 5 and 14 displaced sheets (1.1 and 2.1 percent of the
occupied cells; the three surveys before them 8, 9 and 13): the count goes
with the first pass's drift, which a closure does not undo.

What lays a sheet is read from the flight's own records
(`tools/survey_sheets.py RUN --truth GRID --reanchored`): a sheet is laid in the
first of the flight's memory snapshots that holds half of it, and the
estimate's error against the truth over that time says whether the estimate
can have laid it.

| Flight | Sheets as laid | Farther off the truth than the estimate was | Re-anchored by ideal closures | With the estimate's whole error taken out |
| --- | --- | --- | --- | --- |
| r4233, before the closures, 1537 m | 19 | 2 | 19 | 5 |
| r4234, before the closures, 593 m | 13 | 6 | 13 | 9 |
| r4299, 597 m | 8 | 4 | 8 | 5 |
| r4300, 1090 m | 9 | 2 | 9 | 3 |
| r4301, 997 m | 13 | 3 | 12 | 4 |
| r4317, 1087 m | 5 | 3 | 5 | 3 |
| r4319, 798 m | 14 | 8 | 12 | 8 |

Three to nine sheets of every map, the maps before the closures among them,
are laid by no estimate: the stereo depth's own returns where no surface
stands (one over the start in every map, 1.5 to 2.25 m off the truth with the
estimate 0.05 to 0.09 m off; r4319's largest 4.5 m off with the estimate
0.35 m off). The others are laid on the first pass before any return (r4300:
the estimate 1.3 to 2.2 m off from the 435th second, its first closure at the
735th), and a memory moved with the closures would keep them: with every
cell moved by the share of an ideal closure's correction that falls on its
moment, spread over the path between the closure's keyframes, a map loses
none to two sheets. The memory therefore stays as laid (K92), and the count
of sheets follows the first pass's error and the depth's artefacts, neither
of which a closure reaches.

The depth's artefacts were traced to their frames the same day and removed
(specification K94: the far search answered for surfaces nearer than its
reach, the near one for far surfaces). A replay lays its memory by the
recorded poses, so the rule is read on a flight's own frames and poses
(`tools/replay_memory.sh DIR TAG 0.5`, then `tools/survey_map.py` and
`tools/survey_map_check.py`; on the code before the rule r4319's replay holds
the flight's memory cell for cell):

| Flight's frames and poses | Sheets as flown | Sheets by K94's rule | Displaced cells as flown | By the rule |
| --- | --- | --- | --- | --- |
| r4317 | 5 | 2 | 1093 | 555 |
| r4319 | 14 | 4 | 2403 | 898 |

Every sheet left stands 0.56 m off the truth: the estimate's on its first pass.

Over the open sky without the satellite signal nothing brings the estimate
back, and what it publishes of its own error was wrong by an order: the
filter's sigma 0.44 m after 1.6 km with the estimate 3 to 11 m from the truth.
Since 2026-11-28 the published horizontal sigma carries the drift (K95: half a
percent of the path flown with no absolute position; `tools/drift_share.py`
reads the share on any flights), and such a flight's goals are judged within
two sigma plus the capture radius (R2). Over ten loops of 1.6 km the error is
0.43 percent of the path at the median, 0.88 at the 95th percentile and 1.16
at the most.

Flown on the rule (897b2169, 2026-11-28), three Urban surveys and the
acceptance after them (r4338 to r4347: 1.403 and 2.295 m/s, no check failed,
no contact; `tools/survey_map_check.py`, `tools/survey_sheets.py`,
`tools/loop_closures.py`, `tools/estimate_error.py`):

| Flight | Length, m | Closures accepted / wrong | Estimate's error, p50 / p95 / at the return, m | Home by the truth, m | Displaced sheets | Farther off the truth than the estimate was | With the estimate's whole error taken out |
| --- | --- | --- | --- | --- | --- | --- | --- |
| r4335, Urban survey | 578 | 8 / 0 | 0.28 / 0.44 / 0.12 | 0.24 | 7 (1.8 %) | 0 | 0 |
| r4336, Urban survey | 1251 | 25 / 0 | 0.37 / 1.04 / 0.05 | 0.43 | 8 (2.0 %) | 0 | 1 |
| r4337, Urban survey | 665 | 59 / 0 | 0.37 / 0.76 / 0.03 | 0.28 | 12 (5.1 %) | 1 | 3 |

The maps before the closures held 19 and 13 sheets (r4233, r4234), the three
before the rule 8, 9 and 13. No map carries the sheet over the start or a
surface behind a near one. The count now follows the first pass's error alone
(r4337: the estimate 0.5 to 0.8 m off from the 535th to the 626th second,
its frame turned 0.86 degrees over the flight). The one sheet the estimate did
not lay (r4337, 64 cells 0.63 m off, a wall's top seen from 7.7 m at the
frame's edge during the take-off) is the far search's own error at range: the
confident depth is a depth along the axis, and at the edge of a 120 degree
frame 5.2 m of it is 9 m of range.

What a replay does not show is the obstacle memory: the replayed planner and
memory read the autopilot's position as the flight recorded it.

Flown on 2026-11-26 with the closures acting (three Urban surveys and three loops over the open sky without the
satellite signal; `tools/loop_closures.py RUN`, `tools/estimate_error.py`, `tools/survey_map_check.py`):

| Flight | Length, m | Closures accepted / wrong | Estimate's error, p50 / p95 / at the return, m | Home by the truth, m | Displaced sheets |
| --- | --- | --- | --- | --- | --- |
| r4237, Urban survey | 903 | 132 / 0 | 0.43 / 0.64 / 0.06 | 0.04 | 9 (6.1 %) |
| r4238, Urban survey | 1120 | 41 / 0 | 0.30 / 0.58 / 0.03 | 0.83 | 9 (2.0 %) |
| r4239, Urban survey | 1100 | 7 / 0 | 1.06 / 2.13 / 0.38 | 0.47 | 16 (11.7 %) |
| the base, r4233 and r4234, no closures | 1537, 593 | | 1.03 / 1.38 / 1.11 and 0.20 / 0.59 / 0.21 | 1.18, 0.44 | 19 (23.2 %), 13 (3.0 %) |
| r4240 to r4242, open sky | 1576 to 1651 | 0 | p95 10.79, 4.88, 7.87 | the return 9.62, 3.22, 8.13 | |

The gates in flight: the innovation's dropped 17 closures, every one wrong by the truth; the plane's 111, of
them 44 right. The estimator's frame took 68.0 ms at the median and 81.7 at the 95th percentile (r4237; K53's
65.4 and 81.7), a keyframe's reading 100 to 180 ms at the median and 258 at the most. On r4239 item 40's
registration turned the frame by a degree between the 150th and the 300th second, before the first return; the
closures read it (1.4 to 1.6 degrees of innovation in heading at the 740th second) and leave the heading, and
the cells of the first pass were laid: 2.13 m at the 95th percentile and sixteen sheets. Over the open sky no
keyframe had a candidate (the estimate is farther from the places it comes back to than the candidates' radius, and
their look is not recognised when the radius is widened: the trial above): nothing is closed there, and the return
stays as the dead reckoning leaves it.

With the registration's target heading bounded to 0.7 degrees (K57, 2026-11-27: unbounded it had walked to 2.5,
1.6 and 2.2 degrees on the three surveys above, with the closures acting and only read alike) three more surveys
were flown, and the acceptance after them (r4302 to r4311: 1.374 and 2.380 m/s, no check failed):

| Flight | Length, m | Closures accepted / wrong | Estimate's error, p50 / p95 / at the return, m | Home by the truth, m | Displaced sheets |
| --- | --- | --- | --- | --- | --- |
| r4299, Urban survey | 597 | 5 / 0 | 0.27 / 0.57 / 0.36 | 0.81 | 8 (1.8 %) |
| r4300, Urban survey | 1090 | 10 / 0 | 0.64 / 1.66 / 0.07 | 0.42 | 9 (3.8 %) |
| r4301, Urban survey | 997 | 18 / 0 | 0.63 / 1.05 / 0.04 | 0.25 | 13 (6.7 %) |

The sheets that remain are the first pass's: a closure brings the second pass to the first and leaves the memory
as it was laid (the register's row).

#### Whether The Lidar Set Needs A Loop Closure

Measured on 2026-11-26 (roadmap item 41), surveys on the lidar set in the two held-out worlds and on Urban:

| World | Run | Commit | Length, m | Estimate's error, p95 / at the end, m | Home by the truth, m | Displaced sheets (share of the occupied cells) | Error's slope, m/km | An ideal closure of pose and heading, p95, m | Notes |
|---|---|---|---|---|---|---|---|---|---|
| finals | r4253 | 96daec70 | 1751 | 2.81 / 0.88 | 1.04 | 9 (12.4 %; 714 cells 1.0 m off) | +0.94 | 0.43 | one vantage acknowledged 2.63 m off; the heading 2.4 degrees off at p95 |
| finals | r4254 | 96daec70 | 1818 | 5.85 / 4.89 | not come home in 1800 s | 11 (24.5 %) | +4.60 | 0.38 | 43 vantages acknowledged 4.3 to 5.9 m off after 25.7 s on an unobserved axis, healthy throughout |
| cave | r4255 | 96daec70 | 1785 | 1.15 / 1.66 | the survey did not end | none in the volume | +0.54 | 0.96 | left its box (K59's repair of the day) |
| urban | r4257 | 96daec70 | 600 | 0.29 / 0.10 | 0.26 | none | +0.02 | 0.13 | |
| cave | r4258 | f0477c82 | 2531 | 0.88 / 0.47 | 0.39 | 3 (5.2 %; 113 cells 1.5 m off) | +0.30 | 0.25 | |
| cave | r4259 | f0477c82 | 1916 | 0.78 / 0.81 | 1.01 | 7 (10.8 %; 430 cells 0.71 m off) | +0.32 | 0.28 | |
| finals | r4265 | 6507cdfe | 1206 | 0.60 / 0.64 | 0.45 | 1 (3.9 %; 327 cells 1.0 m off) | +0.47 | 0.18 | |
| finals | r4267 | 6507cdfe | 1531 | 1.07 / 1.05 | not come home in 1800 s | 8 (12.4 %; 377 cells 1.0 m off) | +0.72 | 0.42 | |
| cave | r4268 | 6507cdfe | 2454 | 0.96 / 0.28 | 0.76 | 2 (2.9 %) | +0.18 | 0.38 | the longest the world gave |

| Record | Pairs of different places (10 m apart or more) | Accepted by the estimator's health rule | As good as a true revisit | Pairs of the same place (within 1 m, 30 s apart) | Registered within 0.5 m of the truth |
|---|---|---|---|---|---|
| finals, the survey r4267 | 1000 | 953 | 0 | 1000 | 1000 |
| cave, the survey r4268 | 1000 | 1000 | 0 | 670 | 670 |
| finals, point to point through its tunnels, r3916 | 5000 | 4975 | 0 (2 of another 1000, the places 14 to 46 m apart) | 232 | 232 |

**The verdict: the lidar set needs a loop closure in the held-out worlds; on Urban it does not on the lengths
measured (600 m here, 1124 m at stage 0).** By the rule of stage 0: a wall laid twice lies in every finals map and
every cave map of a survey that ended (one to eleven sheets, up to a quarter of the occupied cells, the truth's own
surface held beside most of them); the estimate ran 2.8 and 5.9 m off at the 95th percentile on two finals flights
and 44 vantages were acknowledged beyond the capture radius of 2.0 m; the error grows with the path by 0.2 to 0.9 m
a kilometre on every flight without a slip, which is 2.0 m after 2.1 to 11 km, and by 4.6 where an unobserved axis
carried the estimate 5.5 m in 25.7 s (K70 bounds the time, not the place). Home itself was never acknowledged
beyond the radius. An ideal closure of the pose and the heading at every return (`tools/ideal_closure.py --turn`)
leaves 0.18 to 0.52 m at the 95th percentile on the flights that returned, and the maps' sheets were laid after
the first return on every flight (`tools/survey_map.py --snapshot`: none on r4253 before the 950th second, none on
r4254 before the 670th); a closure of the position alone makes such a flight worse elsewhere (r4255: 1.21 to
2.05 m), because the lidar estimate's error is a turn of its frame as much as a shift (0.5 to 2.4 degrees).

The risk, measured (`tools/lio/false_recognition.cpp`): the estimator's own health rule is no gate for a
recognition, it accepts 95 to 100 percent of the pairs of different places (it keeps the estimator alive on a
floor's two hundred points); a registration "as good as a true revisit" (the matched fraction no less than the
true revisits' fifth percentile, 0.81 to 0.91, the residual no more than their 95th, 0.053 to 0.065 m) is met by
none of 7000 pairs of different places and by 2 of another thousand in the finals world's tunnels, where the
matched fraction of different places comes within a few hundredths of a true revisit's (0.86 at the 95th
percentile against 0.90 at the fifth) and the residual alone tells them apart, by a factor of two.

Ways to do it safely: (1) a revisit proposed by the estimate, as the stereo set's is (the old keyframes within
the drift's bound of the pose), registered scan to submap, gated on the residual and the matched fraction of a
true revisit, on the agreement of several old keyframes and on the innovation against the estimate, into the
pose graph of stage 2 with the heading taken; (2) Kitware's LidarSlam as a dependency (TEASER++ and g2o; its
closure not in its ROS 2 wrapper); (3) no closure and the survey kept under a kilometre. Recommended: (1), the
graph and the gates being in the tree, with the tunnels' gate set from records like r3916 before any flight.
Not implemented in this goal: the check ends with the verdict. Built on 2026-12-08 by way (1): below.

#### The Lidar Set's Loop Closure (K107)

Built on 2026-12-08 (`lidar_loop_closure.hpp`, the estimator node's `loop_closure`: act, measure or off; act).
The closure lives beside the filter and does not touch it: the node keeps a keyframe every half metre of a
healthy estimate (the scan thinned as the estimator registers it) and reads one every metre on a thread of its
own, taking the reading twenty scans (2 s) after its keyframe whatever the thread's pace, so that a flight and its replay
take it at the same scan. An accepted closure enters a pose graph over the keyframes with its heading
(`pose_graph_4dof.hpp`, the stereo set's), and the estimate the node publishes, to the autopilot and to the
mission check, follows by a bounded turn and shift (0.2 m/s and a degree a second) the frame that puts the newest
keyframe where the obstacle memory has its place (K116): against the first keyframe laid within 1.5 m of it, as
the graph has the two, that one where it was laid, and what the graph has taken off a stretch carried on the IMU
added, not followed. The obstacle memory stays as laid (K92). Until 2026-12-12 the frame followed the graph's
newest node; the graph shares a loop's error out over keyframes already laid, so a later lap of a patrol was
published 0.13 m at the median beside the first lap's laying, 58 percent of its scans half a voxel or more off
(r5157's record replayed, `tools/lap_shift.py`); with the rule 0.05 m and 19 percent, the error against the truth
0.16 m at the median against 0.11.

The gates were set on seven records before any of the code (`tools/lio/closure_gates.cpp`, `closure_gates_read.py`;
`log/tools/scm/part3/closure/gates.md`): the candidates are the old keyframes (30 s and 20 m of path back) within
the drift's bound of the estimate, 2.0 m and 2 m a kilometre, the three nearest 2 m of path apart, each registered
from the estimate against a submap built as the estimator builds its own; a registration passes with a matched
fraction of 0.75 and 200 points and a residual of 0.06 m, its move from the estimate within 4.0 m and 3 degrees; a
closure is two that agree, its pair claiming 1.5 m or less from its old keyframe. On the records no stress pair of
places 10 m apart passed (14 000 of them, each registered at the other's estimated place against two old
keyframes), no closure paired keyframes more than 2.0 m apart, every agreeing registration lay within 0.5 m of the
truth's relation, and 147 of the 155 loops were closed. In the finals world's tunnels two stress pairs 42 and 44 m
apart pass every gate but the residual, and that by 2 mm; the candidates' bound keeps them out by 37 m.

| Record | World | Without the closure: p50 / p95 / end, m | With it | Closures (false) |
|---|---|---|---|---|
| r4253 | finals | 0.49 / 1.70 / 0.48 | 0.09 / 0.40 / 0.02 | 170 (0) |
| r4254 | finals | 5.99 / 6.46 / 6.11 | 0.17 / 6.20 / 0.28 | 39 (0) |
| r4258 | cave | 0.21 / 0.95 / 0.31 | 0.07 / 0.16 / 0.02 | 262 (0) |
| r4267 | finals | 0.50 / 1.01 / 0.92 | 0.10 / 0.53 / 0.03 | 82 (0) |
| r4268 | cave | 0.68 / 1.20 / 0.22 | 0.31 / 0.52 / 0.04 | 244 (0) |
| r3916 | finals, point to point | 0.80 / 1.67 / 0.75 | 0.52 / 1.15 / 0.86 | 8 (0) |

The estimator replayed over each record by `tools/lio/replay_lio.cpp` (`closure=act`; the records' IMU, attitude
and barometer by `tools/lio/extract_stack_bag.py --inertial`), the error by `tools/lio/closure_replay_error.py`
against the truth; the replays with the closure twice, equal to the last digit, and the ones without it equal byte
for byte to the commit before the closure. r4259 is not in the table: its replay turns 73 degrees on the pad before
any closure (its flight held 0.78 m). The estimator's own registration time is unchanged (r4267 alone: 31.5 and
34.0 ms at the 95th percentile without, 33.4 and 32.0 with).

r4254 slips 6 m along a tunnel's axis in 26 s of degenerate scans (840 to 866 s), healthy throughout, and no old
keyframe lies within the bound after it. Two things were added for it: the bound grows by 0.25 m/s of the time the
estimator carried a degenerate axis between the two keyframes, and over the grown bound up to eight more old
keyframes are tried, each from its own place (the vehicle back where it was); every registration must observe
every axis at the estimator's own degenerate floor (0.005 a point; the records' passing registrations read 0.018 at
the least), and the graph's odometry across the dead reckoning is held to its growth, not to a centimetre. Without
the information gate the hypotheses accepted a place 4.5 m off on the unit test's hall, three of them a metre apart
sliding to one wrong minimum. With both, the slip is closed at the first return over ground seen before it, 296 s
later, and the estimate is 0.1 to 0.2 m off from there; the quarter of the path between holds the 6 m, and the 95th
percentile stays at 6.20 m. A closure corrects at a return and not before. A reading with the carried hypotheses
registers up to eleven candidates, 1.1 to 1.2 s in the finals world's tunnels, and is taken twenty scans after its
keyframe: taken after five, the scan's thread waited for it and the estimator's pose stood 0.7 s (r5001).

#### Two Estimators On One Vehicle (K108)

Whether a manager that hands the autopilot's estimate from one estimator to the other by their health would pay was
measured on 2026-12-08 on the one record that carries both sensors: r4867, the open sky's full set (the stereo
estimator with the satellite signal drives the autopilot, K102), the signal lost at 58.47 s for 90 s. The lidar
estimator was replayed over the flight's scans, IMU, attitude and barometer (`tools/lio/replay_lio.cpp`) beside the
flight's own stereo estimate, both laid on the truth by the 15 s before the loss:

| Segment | Stereo: error p50 / p95, m | Lidar: error p50 / p95, m | The lidar's own health |
|---|---|---|---|
| The 40 s before the loss | 1.41 / 1.62 | 0.52 / 0.75 | information 0.14 a point at the median |
| The brake | 0.87 / 1.06 | 0.81 / 0.90 | 0.09 |
| Without the signal | 1.28 / 2.56 | 4.28 / 29.40 | under 0.001; 72 percent of the scans degenerate |
| After its return | 2.22 / 2.81 | 71.6 / 102.1 | 0.04; 30 percent degenerate |

By the rule set for it (the second estimator nearer the truth by half and by a metre, and the first's health there
told apart from where it is right) no stretch pays: the lidar is better only before the loss, by 0.89 m at the
median, where the signal holds the estimate; over the open ground without the signal it sees a flat floor and runs
off, which its own health says. No record of a tunnel carries both estimators, and the launch runs them never
together (the lidar estimator on the gnss_shadow and lidar_inertial profiles, the stereo one on the visual
profiles). The manager is not built.

### On Real Recordings (EuRoC MAV)

Roadmap item 25: the camera estimator replayed on real recordings, with no
simulator. The stereo pair is configured by its calibration (specification
K33): each camera's pinhole intrinsics and radial-tangential distortion, the
right camera's frame from the left one's and the left camera's pose in the
body; both camera nodes rectify the pair before matching (OpenCV's stereo
rectification, the valid pixels kept), the tracker sees the rectified
pinhole and the depth's points go back into the physical camera's frame. The
simulated pair is configured as the ideal pair it is and its frames pass
untouched, so the flights are unchanged.

The EuRoC MAV dataset (ETH Zurich, a VI-Sensor on a hexacopter: a global
shutter stereo pair at 20 Hz, 752 x 480, an ADIS16448 IMU at 200 Hz, a Vicon
reference) is published on the ETH Research Collection (DOI
10.3929/ethz-b-000690084) as one archive per room; the Vicon room 1 archive
holds V1_01_easy, V1_02_medium and V1_03_difficult. The data stay in
`$DRONE_GAZEBO_HEAVY_DATA_DIR/datasets/euroc/`; `tools/vio/euroc_to_replay.py` turns a
sequence into the replay's record (the sensor's IMU frame has x up, so every
stream is turned into a forward-left-up vehicle frame, as the simulated
vehicle's) and `tools/vio/euroc_report.py` measures a replay against the
reference. The filter starts on the reference's pose at the first frame, at
rest, as on the simulator's records.

| Sequence | Path | ATE (4-DOF aligned) | Without alignment | RTE over 10 m | At the end |
| --- | --- | --- | --- | --- | --- |
| V1_01_easy | 58.6 m | 0.050 m | 0.172 m | 0.183 m | 0.06 m, 0.11 % |
| V1_02_medium | 75.9 m | 0.046 m | 0.103 m | 0.111 m | 0.13 m, 0.17 % |
| V1_03_difficult | 78.9 m | 0.115 m | 0.341 m | 0.165 m | 0.33 m, 0.42 % |

Features are used on 92 to 97 % of the frames; the rectified focal length is
436.2 px and the baseline 0.110 m. Against the simulator's first passes, 0.1
to 0.4 percent of the path, the real recordings drift alike, the fastest and
darkest of the three (V1_03, motion blur) the most.

**The reference beside ours (2026-10-27, specification K50).** OpenVINS
(rpng/open_vins at 69488123, the stereo MSCKF with its EuRoC configuration,
online camera calibration, 200 KLT points; built without ROS in the tool
image of `tools/tools_image.sh` and fed the sequences by
`tools/vio/openvins_euroc.cpp`) on the same three sequences, measured by the
same `tools/vio/euroc_report.py`. The report takes the relative error on the
yaw-aligned estimate and the end's drift after the first five seconds'
alignment, since OpenVINS starts in a frame of its own; ours starts on the
reference's pose, so its figures are the raw ones above.

| Sequence | Ours: ATE, RTE over 10 m, at the end | OpenVINS: ATE, RTE over 10 m, at the end |
| --- | --- | --- |
| V1_01_easy | 0.050 m, 0.065 m, 0.06 m (0.11 %) | 0.057 m, 0.082 m, 0.18 m (0.31 %) |
| V1_02_medium | 0.046 m, 0.047 m, 0.13 m (0.17 %) | 0.080 m, 0.092 m, 0.17 m (0.23 %) |
| V1_03_difficult | 0.115 m, 0.130 m, 0.33 m (0.42 %) | 0.058 m, 0.083 m, 0.07 m (0.08 %) |

Ours is the reference's equal or better on the easy and the medium sequence
and twice worse on the difficult one, where the reference's tracker holds
through the motion blur of the dark fast passes. The machine hall sequences
were not downloaded: the ETH server answered nothing on 2026-10-27.

**The references that close loops (2026-11-26, roadmap item 41 stage 3).**
ORB-SLAM3 (UZ-SLAMLab/ORB_SLAM3 at 4452a3c4, V1.0, its stereo-inertial EuRoC
example and settings; GPLv3) and Kimera-VIO (MIT-SPARK/Kimera-VIO at ce8c59b7
with Kimera-RPGO at d28b4df0, its EuRoC parameters, the loop closure detector
on; BSD 2-Clause) stand beside ours with its loop closures
([Loop closure](#loop-closure)), each in an image of its own
(`tools/tools_image.sh orbslam3`, `tools/tools_image.sh kimera`; Ubuntu 20.04,
as their authors build them). Nothing of either is linked into or copied to
the package. `tools/vio/closure_references.sh` runs the three over the same
three sequences and writes the table; the absolute trajectory error is
`tools/vio/euroc_report.py`'s. The references start in frames of their own
(ORB-SLAM3's is its first body frame, not level), so their trajectories are
first laid on the reference by a rigid fit (`tools/vio/trajectory_csv.py`), a
six-degree alignment; ours starts on the reference's pose and is aligned
about the vertical alone, the harder of the two measures.

| Sequence | Ours, closures off | Ours, closures on | ORB-SLAM3 | Kimera-VIO, its odometry | Kimera-VIO, its pose graph |
| --- | --- | --- | --- | --- | --- |
| V1_01_easy | 0.050 m | 0.042 m, 13 closures | 0.039 m, no loop detected | 0.059 m | 0.939 m, 31 closures kept of 207 |
| V1_02_medium | 0.046 m | 0.046 m, 18 closures | 0.019 m, 1 loop closed | 0.058 m | 0.320 m, 36 of 79 |
| V1_03_difficult | 0.129 m | 0.128 m, 15 closures | 0.025 m, 1 loop detected and refused | 0.090 m | 0.319 m, 9 of 49 |
| NTU VIRAL eee_01 (237 m, 399 s), lost by every system | 462 m, 21 restarts | 462 m, no closure | 97.9 m over 208 s, 128 resets of its map, no loop | 557 km over 269 s | the same |

The room is 8 m across and the paths 59 to 79 m: an odometry drifts a
decimetre there, and a closure has little to return. Ours takes 13 to 18
closures a sequence and none moves the estimate off: the error at the end
of the two easier sequences falls from 0.07 to 0.02 m and from 0.13 to
0.06 m, the trajectory error by 0.008 m on the first and not at all on the
others, where the error is the filter's own within a pass (the fast dark
passes of V1_03). ORB-SLAM3 is the bar: 0.02 to 0.04 m, two to five times
better than ours on the medium and difficult sequences, by its map and its
bundle adjustment more than by its loops (none to one a sequence; the count
differs between runs, the system is threaded). Kimera-VIO's odometry is
ours' equal on the first two sequences and better on the third; the
trajectory of its pose graph, with its parameters as shipped, is several
times worse than its own odometry, the closures its outlier rejection keeps
included, and is given as measured, not tuned.

NTU VIRAL's eee_01 was turned into the same layout
(`tools/vio/ntu_viral_to_asl.py`; ORB-SLAM3's settings by
`tools/vio/orbslam3_settings.py`) and gave no figure: all three systems lose
the estimate on it (ours tracks 10 to 46 corners where it asks for 200, uses
features on a quarter of the frames and is restarted sixteen times;
ORB-SLAM3 builds four maps and ends kilometres away; Kimera-VIO's smoother
becomes indeterminate). Three unrelated estimators failing on one converted
record say the conversion or the IMU's stated noise is at fault before any
of them, and the row is not a measure of the estimators. A second attempt
(2026-11-27) found the IMU's samples two to a stamp in the bag and retimed
them to their period of 2.56 ms; nothing changed (ours 20 restarts and 11
corners at the median, ORB-SLAM3 189 resets of its map, Kimera-VIO six
seconds), while the pair itself is sound (the right camera 0.259 m to the
right, 390 to 670 matches a pair). A third attempt gave the IMU's noise as a density (the calibration states the
standard deviation of a sample) and is the row of the table: every system
is still lost, and the figures measure no estimator. The cause is the
recording's stereo geometry against these systems' kind. Its scene is far
(a disparity of 2 to 7 px at the median after rectification, 15 to 50 m;
under one point in a hundred within 6.4 m), and the rectification by the
dataset's extrinsics, each camera calibrated against the IMU by itself,
leaves the pair 1.3 px apart vertically at the median (2.4 at the 90th
percentile) and a median disparity of -0.3 px over 41 110 matches of 57
frames: the cameras' relative turn is known less well than a depth at that
range asks (a degree of yaw is 7 px). The relative pose read from the
matches themselves takes the vertical error to 0.07 px and cannot give the
baseline's direction, which a far scene does not observe. All three
systems are stereo-inertial on a rectified pair; the dataset's authors run
VINS-Fusion, which refines the extrinsics as it goes. The recording is not
a measure of these three, and the register names what would make it one.

### On A Real Lidar Recording (NTU VIRAL)

Roadmap item 25's lidar question: a real sweep moves during its 100 ms and
the lidar-inertial estimator registers it at one instant, as the simulator's
organised cloud allows. NTU VIRAL's eee_01 (a UAV over a carpark, 399 s, an
Ouster OS1-16 gen 1 at 10 Hz, 1024 x 16, a VectorNav VN-100 at 385 Hz, a
Leica prism as the reference at 20 Hz for 47 to 383 s, 237 m of path and 10 m
of height) is turned into the replay's record by
`tools/lio/rosbag1_to_record.py` (the lidar in the body by the sequence's
`lidar_horz.yaml`, the body forward-right-down as the autopilot's) and the
estimate measured by `tools/lio/record_report.py` through the same report;
the reference is the prism's position, 0.4 m from the body's origin, a floor
of that size on every figure below, the same for both estimators. FAST-LIO
(hku-mars/FAST_LIO at cc3c9e8b, the ROS2 branch, per-point motion
compensation by the IMU, 3 iterations, a 0.5 m map) runs in the tool image
on the converted bag at real time (`tools/lio/fastlio_record.sh`,
`tools/lio/fastlio_ntu_viral.yaml`).

| Estimator | The sweep's stamp | Path | ATE (4-DOF aligned) | RTE over 10 m | At the end | Registration p50 / p95 |
| --- | --- | --- | --- | --- | --- | --- |
| Ours (K45) | the sweep's start, as the Ouster stamps it | 130 m to the loss | 0.409 m | 0.421 m | lost at 228 s: the registration's information fell from 0.30 to 0.05 in the open carpark, the estimate unhealthy for the rest of the record | 20.5 / 110 ms, 1146 of 3987 scans over 100 ms |
| Ours (K45) | the sweep's middle (the one probe: the record's stamps moved by 50 ms) | 237 m | 0.255 m | 0.241 m | 0.48 m, 0.20 % | 16 / 32 ms, none over 100 ms |
| FAST-LIO | per-point compensation | 237 m | 0.379 m | 0.379 m | 0.99 m, 0.42 % | kept real time: 3906 of 3987 scans |

The error by 20-s windows: ours at the middle stamp p50 0.13 to 0.34 m, the
height within 0.1 m of the truth throughout (K45's level and height on a
real IMU); FAST-LIO p50 0.22 to 0.46 m. So the moving sweep is the
difference between losing the map and a drift of 0.2 % of the path, and the
stamp at the sweep's middle, a convention of the driver, is what the board's
lidar driver needs at least (`hardware_builds.md`); per-point compensation
is not what sets FAST-LIO apart on this recording. The estimator's health
rule, tuned on the simulator's 360 x 181 lidar, is what gives up on a
16-beam sweep in an open space, and it is not touched here.
