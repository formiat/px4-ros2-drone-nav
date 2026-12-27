# Changelog

Code releases are tagged `vMAJOR.MINOR.PATCH` on `main`. Environment asset
bundles are released separately under `environment-assets-*` tags; each code
release names the asset tags it was validated with.

## Unreleased

- **No flight is begun on an estimate that moves under a vehicle that stands** (specification K136; the
  register's row on the stack arming on such an estimate). While the vehicle is disarmed before its flight and
  the autopilot's local position reads a speed over 0.25 m/s, and for a second after, the offboard gives the
  autopilot no stream: the autopilot takes offboard only with one, so the pilot's start waits until the estimate
  stands (`PRE_ARM_HOLD estimate_moving=true`). The stack still arms nothing (K29). Not flown yet: its flights are
  owed (a start on a host short of CPU, Urban five and five).
- **Six standing laws are counted where they change a tick** (the rule index; K9, K17, K27, K68, K75, K89). Their
  signatures stood in every tick and said only that the code ran. New in the tick record: `sensor_frame_share`
  (K9: under one where the frame took something off the range), `height_error_readings` (K27: the body half a
  metre lower or higher bounded the clearance), `vertical_braking` (K68: the stop charged less than level flight
  has), `open_sky_promise` (K75); in the offboard's line `OFFBOARD_PLANNED_HORIZON_APPLIED` the counter
  `led_yaw_rate_setpoints` (K17); K89 is read by its promise over the floor of 0.2 s. `tools/rule_activity.py`
  reads `track key < number` and no longer `track key present`. Counters and flags alone.
- **The gate's verdict names the tree it judged** (roadmap item 52). `tools/gates.sh` writes
  `log/tools/gate_tree.txt` (`tools/tree_hash.sh`: the working tree's git tree hash) before its flag in each of
  its ways, and `tools/release_check.sh` fails where that tree is not the one that stands: a flag left by an
  earlier gate no longer passes for a tree no gate has seen.
- **`production_mppi_node` is cut by meaning** (roadmap item 52; the register's row on the node). Four subsystems
  that were parts of one class in thirty-two files are classes of their own in their own files, none of which
  includes a header of the node: the diagnostics and their formats (`ProductionMppiDiagnostics`), the world's
  inputs and the distance fields (`ProductionMppiWorldInputs`), the flow of the mission's goals
  (`ProductionMppiMissionFlow`) and the holds with their leases (`ProductionMppiExecutionHolds`). The node is the
  ROS boundary and the planning tick: 21 sources and 7605 lines where it was 32 and 11 571. No parameter, threshold
  or log line changed; both replay records read the base's poses and tick after each cut, and Urban five and five
  flew without a failed line (r5887 to r5896).
- **A rule index** ([`docs/rule_index.md`](docs/rule_index.md); item 52, the owner's "put the rules in order" of
  2026-12-18): one row for every rule K of the specification with its kind, where it is in the code, the test
  that holds it and the signature a flight's records show when it acts; a script test keeps it. Every rule of
  execution has a signature, thirteen of them new in the logs: `drag_readings`, `fast_drag_readings` and
  `height_priors` in `VISUAL_INERTIAL_ODOMETRY`; `outside_level_scans`, `outside_height_scans` and
  `outside_heading_scans` in `LIDAR_INERTIAL_ODOMETRY`; `lone_dropped` in `STEREO_DEPTH`; `grazed_kept` and
  `rays_ended_at_surface` in `LIDAR3D_MEMORY`; `nodes_placed_vertically` and `nodes_moved` in
  `PERSISTENT_PLANNER3D stage=complete`; `column_limited` and `voxel_readings` in the tick record; the offboard's
  line `REST_ANCHOR kept=true`. Counters and lines alone; Urban five and five flew on them without a failed line
  (r5898 to r5907).
- **The rules that act, counted** (`tools/rule_activity.py`; item 52's ablation in the owner's wording of
  2026-12-18). Over the 968 kept flights, of the 98 rules of execution 96 acted in a flight and 87 in a flight a
  series counted; the eleven that read nought among the counted flights are rules of the battery, the light and
  the fault ladder, of smoke and of the dark hall (scenarios flown outside a series), a switch no kept flight sets
  (K91) and a signature a day old (K133). None could have acted and did not: no rule is removed.
- `tools/replay_when_quiet.sh` replays a record when nobody else loads the host's CPU and GPU, for a reading of the
  planner's tick; `tools/flight_without_gpu.sh` takes other goals (`GOALS`), and a flight to two goals executes
  the goal's capture and the change of leg, which a replay does not.
- **A flight whose simulated autopilot lost its level on the pad is void** (specification A18). On a host that
  gives the autopilot's process too little CPU its attitude drifts at rest, the lidar estimator follows it off the
  pad, and a vehicle that still arms lifts on that estimate: a short flight of CI met the staging area at liftoff
  (run 51920862486), reproduced on two CPUs of the workstation. The mission check now measures the autopilot's tilt
  against the truth's in the first half second of the records and prints `VOID` over 2 degrees (0.25 at the 99th
  percentile of 642 kept flights, 7 to 19 in the six that started wrong); `tools/flight_without_gpu.sh` returns 2
  on a void flight and CI's flight job flies once more.
- **CI replays the kept records and flies a short flight** (roadmap item 46, the owner's wording of 2026-12-18;
  [`docs/testing.md`](docs/testing.md), "Continuous Integration"). The replay gate's two records are the files
  of a release of their own, the tag `replay-bags-v1`, a storage and not the latest release (7.46 GB in five
  parts, each with its SHA-256; `tools/replay_bags.py` and `tools/replay_bags_manifest.json`). The x86-64 job
  fetches them, checks every digest and replays each with no GPU, the MPPI on its CPU engine
  (`tools/replay_without_gpu.sh`): the lidar record at its own rate, the stereo record at 0.25, the runner
  reading the workstation's own figures (0.016 and 0.023 m at p95). A new job flies one short flight of the lidar
  set on a push to main, the simulator rendering in software, judged by R1 and R2
  (`tools/flight_without_gpu.sh`); it accepts nothing. Measured before it: the lidar's scans come at their own
  rate without a GPU, the stereo pair's frames do not (2.9 to 6.9 of 7.5 a simulated second), and the replay
  without a GPU judges the estimators, not the plan.
- **The launch's waits are seconds of simulation in a slowed flight** (specification K135). The waits before
  the autopilot's parameters and before the stack's launch were wall seconds at every factor. At a factor of 0.2
  the stack was launched 1.6 s of simulation after the autopilot: the lidar estimate moved while the vehicle
  stood on its pad, and one flight lifted off on the tilt that had spoiled and met the ground (r5858, a flight
  with no GPU on four CPUs). The wall wait is now the value over the factor where the factor is under 1. A
  flight of the stereo set at 0.8 waits 10 s where it waited 8. Flown after it: Urban five and five without a
  failed line (r5867 to r5880).
- **The CUDA preflight is skipped for the MPPI's CPU engine** (`MPPI_ENGINE=cpu`): a host with no GPU flies it.
- **An explicit build yields the CPU to the desktop** (`scripts/container_run.sh`, the owner's patch): the
  container of `make build`, `colcon build` or a compiler's command is started under the host's
  `background.slice`; a flight keeps the usual weight.
- CI starts no run on the tag of a storage release (`replay-bags-*`, `environment-assets-*`).

## v0.11.0 (2026-12-25)

The failsafe's last layer, an inspection round an object, and a lidar estimate held where its scans say nothing.
The flight supervisor holds the vehicle to a safety area: a box the scenario gives, checked on the autopilot's own
position whatever the planner believes, answered with the ladder's rungs (roadmap item 44; specification K131). The
autopilot's geofence cannot be that layer, since it needs a global position and the flight has none. The
inspection flies round an object that stands by itself, set down by the scenario, every face of it or the one the
command names, and a wall is no longer flown to from behind round the city (item 47; F26, F27, K128); a frame's
distance is held by the scan's own range (K132), a surface cell is held where the surface is more likely to be
(K110), and the vehicle comes to a stop it is sent to without passing it (K134, the owner's choice of the
planner's arrival). On the lidar set with the camera block mounted beside the lidar, an axis the scans do not
observe is held by the forward stereo pair's velocity and the heading by the magnetometer (item 41; K129, K133):
the slide along a level tunnel is 0.23 m at the most on the records where it was 1.44 m. The clearance laws read
the memory's occupied voxels where the distance field's bound read a contact that was not one (K130): a vehicle in
a shaft's throat is no longer driven at a contact's speed with its body 0.45 m off the walls. The simulator's
judge takes a landing on the seam of a floor's mesh for a landing (A9), found by the set's one failed check.

Beside it: the mission check judges an inspection as an inspection, and `tools/recheck_flight.sh` runs the check
again on kept flights; the finals world's descents to the lower level were read tick by tick and the arrival law
has no part in them (`tools/branch_choice.py`); a rendered recording's RViz half turns with the vehicle and is
drawn as the vehicle's camera looks (the owner's choice of 2026-12-19, K26); the repository has a DOI
(10.5281/zenodo.25420960), and every release from v0.10.0 on is archived under it; the onboard image's build
prints its failure's cause. The owner's decisions of 2026-12-23 stand in the specification and the roadmap: a
flight is flown at real time and slower only where the host is measured not to hold it (A17); the patrol is not
flown in any series; Rust has priority over C++ for what is new (item 56); a neural network is added only where
the owner has allowed or asked for it (item 50).

Validated on Urban Circuit Practice 01 (`environment-assets-urban-v1`) on the flight code of 6d116cb9 (the records
of dff3e041 and 30b7b4d8; only documents, tools that read flights and the version differ in the release commit),
without GNSS, no static map, the clear location, the imperfections profile on, the repository's defaults: the
stereo set five of five, complete and collision-free (r5807 to r5811), 1.405, 1.455, 1.441, 1.395 and 1.374 m/s
(mean 1.414, above the target 1.16), the true position 0.50, 1.13, 1.23, 1.40 and 1.47 m from the goal; the 3D
lidar five of five (r5812 to r5816), 2.527, 2.486, 2.519, 2.145 and 2.648 m/s (mean 2.465, above the target 2.28),
the true position 0.87, 0.60, 0.76, 0.21 and 0.61 m from the goal. No attempt was voided and no check failed. The
other locations, on the same flight code, the rest of the set of forty-three (r5804 to r5806 and r5817 to r5846,
no contact, none annulled): the eighteen meetings with a walking body without a contact, the stopping margin
+0.47 to +3.09 m on the lidar and +0.22 to +2.21 m on the stereo set but for one meeting from the side at -0.07 m
(r5833); the open sky's five 9.586 to 10.042 m/s (mean 9.847, fifteen goals of fifteen; 1.5 percent under the
10.0 of R8's check, the arrival's law at three stops a flight); one flight with the satellite signal lost for 90
s, three goals of three inside two sigma plus 2 m (the first 1.12 m off against 5.00), 6.808 m/s; the open sky on
the stereo set alone 1.636 m/s, nine goals of nine; the cave world on the lidar three goals of three; the finals
world on the lidar three goals of three, each landing read as a landing. The set was flown first on the code
before the crash judge's repair (r5761 to r5803 on feab4b63), where its one failed check, the landing of r5792
read as a crash, found the judge's defect; every group was then flown on the repaired code. The set's table is
`log/tools/release_v0110/full_set_series.md`, the series' tables beside it (`world_series_dff3e041.txt`,
`world_series_30b7b4d8.txt`). The
compatible asset bundles are the tags `environment-assets-*` as they stand: no world's file changed since v0.10.0
(the inspected object is set down by a scenario).

The package version is 0.11.0. No recording and no post go with this release.

Known limits, each a row of `docs/technical_debt.md` (the row's line on this commit in brackets):
- the simulator's judge reads a landing on a curved floor as a crash (a tunnel's tile, r2790), and a touch by one corner on the seam of a level floor's mesh with no vertical normal beside it; the seam met by a skid at rest is repaired in this release [332];
- the open sky's full set flies 9.847 m/s against the 10.0 of its check: a stop is approached no faster than the distance left over 1.09 s, and the flight has three [235, 352];
- with the satellite signal lost the open sky's full set flies 2.2 to 3.5 m/s until the trust returns (6.808 m/s over the flight against 7.54) [234]; over the open sky without the signal no place is seen again [273]; the camera set alone flies the open sky at 1.636 m/s, the pair's braking contract [233, 358];
- the finals world is a maze of two levels: one flight of the three reached its goal by the lower level, 1281 m in 838 s of the 900 [327]; the cave and the finals world on the stereo set are in no set since 2026-12-06 [326];
- the lidar set without the camera block carries a slip along an axis its scans do not observe until it comes back over seen ground [262, 269]; with the block the heading is good to 0.3 to 0.5 degree, and a long flight through the tunnels can still stand over a metre off (1.33 m in one of three; one record of the tunnels replays 1.07 to 1.98 m) [271]; the lidar set with the block is flown at a real-time factor of 0.35 on this host, and its stereo process computes a depth nobody reads [272];
- an inspection's frames face the surface as the last motion left the nose, and the object's top is not framed [366]; the vehicle rests short of a viewpoint as far the second time as the first, and comes to 0.88 m from the object at the least where the clearance law is 0.82 m [367];
- a vehicle in a shaft's throat still crawls where the rollouts read the distance field's bound and the estimate's half metre of height meets the throat's edge [336];
- the stereo set passes over a walking body blind and meets one that comes from the side unread: one meeting of its nine passed 0.61 m from the body with its stopping margin at -0.07 m, no contact [319];
- the stack does not read the surfaces between its airframe (0.39 m) and its body's model (0.9 m) [309]; a vehicle that holds a route does not look for a shorter way through a detour [310]; a goal reached is held where the vehicle stopped, a wall's clearance included [275];
- no scenario flies a climb into a level leg under a ceiling at K127's bound ["Not Flight-Verified", 403];
- the stack as PX4's own mode stays a flag [313]; the vehicle is commanded by a scripted operator, a station's panel is not built [374]; nothing stands between the executed horizon and the command, and whether the safety filter is built is not decided [373];
- CI runs neither the replay of the kept bags nor a flight [392].

The goal of 2026-12-23 and the goal of 2026-12-18, on main from v0.10.0 to this tag:

- **The simulator's judge takes a landing on the seam of a floor's mesh for a landing** (specification A9;
  `landing_contact.hpp`). A landing was a contact whose every normal stood within 25 degrees of the vertical.
  A floor is a mesh, and where a skid's corner crosses the seam of two of its triangles by under a millimetre
  the physics adds a contact on the seam with the seam's own level normal: the mission's landing of r5792 at
  the finals world's goal, level at 0.52 m/s, read as a crash, one landing of thirteen on that floor. Measured
  by dropping the vehicle's model there in the simulator alone. A normal off the vertical is now a seam where
  its point stands at the height of the points the floor holds the body by (within 7.5 mm, half a skid's
  height); a wall beside a skid is met over the skid's height, and a contact with no vertical normal is no
  floor. After it: the finals world on the lidar three goals of three, each landing read as one (r5804 to
  r5806), and the rest of the set of forty-three (r5807 to r5846), no check failed. The physics' contact at a
  place is read without a flight by `tools/contact_drop.sh` and `tools/contact_normals.py`.
- **The whole set flown on this section's flight code** (specification A14; the flight code of `6d116cb9`,
  2026-12-24 and 25): forty-three counted flights, none annulled, no contact, no failed check. It was flown first
  on `feab4b63` (r5761 to r5803), where one check failed: r5792's landing at the finals world's goal was read as a
  crash by the simulator's judge (the entry above; `tools/contact_surface.py` reads the mesh under a contact).
  Every flight executes the judge, so after its repair every group was flown on the repaired code: the finals
  world on the lidar and Urban five and five (`dff3e041`, r5804 to r5816), the meetings, the open sky and the
  cave (`30b7b4d8`, r5817 to r5846). The eighteen meetings with a walking body without a contact, the stopping
  margin +0.47 to +3.09 m on the lidar and +0.22 to +2.21 m on the stereo set but for one meeting from the side
  at -0.07 m (the register's row of a body met unread); the open sky 9.586 to 10.042 m/s (mean 9.847, fifteen
  goals of fifteen; under its 10.0, a row of the register's attempts: the arrival's law at three stops a
  flight, the cruise as before), with the satellite signal lost three goals of three inside their bounds
  (6.808 m/s), on the stereo set alone 1.636 m/s; the cave on the lidar three goals of three; the finals world
  on the lidar three goals of three, one of them by the maze's lower level and back. Urban five and five, every
  goal within 1.47 m by the truth, the stereo set 1.414 m/s (the target 1.16) and the lidar 2.465 (the target
  2.28: the lidar's rows of the register's attempts left). The set's table is
  `log/tools/prerel2/set/full_set_series.md`.
- **The owner's decisions of 2026-12-23, recorded in the specification and the roadmap.** A flight is flown at
  real time, and slower only where the host is measured not to hold it, then at the largest factor it holds
  (specification A17). The patrol is flown in no series, ladder or fix: it is a flight to a point many times over
  (R10 and F24 stand). Rust has priority over C++: what is new is written in Rust wherever Rust serves it better,
  and what exists is rewritten along with the work on it or as a part of a goal (roadmap item 56). A neural
  network is added only where the owner has allowed or asked for it, after its cost on the onboard computer is
  measured and the licences of its weights and data are read (item 50). The following of a target is designed
  with a target that moves as a target does (item 47), and the order of work to version 1.0 is agreed.
- The onboard image's build says why it failed (`tools/onboard_image.sh` prints the tail of every package's error
  log), and the base image's packages are upgraded with the ones the stage installs: after the distribution's
  sync the arm64 image held a newer rclcpp over an older rcl and `px4_ros2_cpp` did not link.
- **An inspection's viewpoint stands where the surface is more likely to be** (roadmap item 47; specification K110).
  A surface cell that no plane of the mission reaches yet was held at its face on the open side, up to a voxel in
  front of the surface that fills it; the viewpoint then stood that much too far, the scan's range said so at the
  rest (K132), and the viewpoint was flown again, 12 s each time: 20 and 31 repeats in 81 and 93 frames. Such a
  cell is now held at its centre. And the range asks for the viewpoint again by the side (specification K132): a
  quarter metre too near, as before, and 0.35 m too far, since the range reads the surface as far as it is or
  farther and the vehicle rests as far short of a viewpoint the second time as the first. Flown on `e5bb74f9`
  (r5753 to r5760, [docs/missions.md](docs/missions.md)): a frame round the object 13.7 to 14.6 s on the lidar and
  14.1 and 14.5 s on the cameras (16.6 and 17.6, 18.0 and 19.9 before), 2 to 6 viewpoints flown again a flight,
  R11 met in all eight; the vehicle comes nearer the object, 0.88 m at the least, the law's 0.82 m kept
  (`tools/inspection_repeats.py`).
- **The mission check judges an inspection as an inspection**: its mean speed is a figure and the mission's own
  `home` at its end no goal given up, so the two failing lines every inspection carried are gone; its passes and
  its return are required. `tools/recheck_flight.sh` runs the check again on kept flights.
- **The arrival law has no part in the finals world's descents** (the register's row of the two-level maze;
  `tools/branch_choice.py`): the route down the ramp is made executable in motion under the clearance laws on the
  code before K134 and after it alike.
- **The vehicle comes to a stop it is sent to without passing it** (specification K134; roadmap item 47's
  inspection). A goal and a route's end were approached by the stopping law alone, which near its end asks the
  speed to fall faster than the loop follows: the vehicle passed its goals at 0.6 to 1.1 m/s and rested 0.15 to
  0.43 m past them, 0.75 m past an inspection's viewpoint at the most, once to 0.80 m from the inspected object
  where the clearance law is 0.82 m. A terminal stop is now approached no faster than the distance left over
  e times the lag the speed laws charge (1.09 s). Six inspections flown with it never came nearer the object
  than 0.97 m; the passes round the object take longer on the lidar, the vehicle resting short of a viewpoint
  more often and flying it again. Urban five and five
  with it: ten goals, the stereo set 1.444 m/s, the lidar 2.334.
- **The lidar set's heading is held by the magnetometer where the camera block is mounted** (roadmap item 41;
  specification K133; [docs/localization.md](docs/localization.md)). Nothing but the scans' registration held the
  lidar-inertial estimate's heading, and it walked half a degree to a degree in ten to fifteen minutes of the
  finals world's tunnels: a metre and more of place a hundred metres on. The registration now takes the field's
  horizontal direction, against its direction at rest, as an outside heading at a five-hundredth of the points' own
  information, as it takes the autopilot's level and the barometer's height; a field turned over 20 degrees is
  left out. The field comes from the camera block's node (`CAMERA_PROFILE=stereo_tof
  NAVIGATION_SENSOR_PROFILE=lidar`); a lidar set without the block flies as before. On three records of the
  tunnels that carry the field the estimate replays 0.57 to 0.71 m off at the 95th percentile, and 0.27 to
  0.94 m over fifteen replays where six of the fifteen stood over a metre without it; two surveys of the
  finals world read 0.12 and 0.26 m (0.78 and 0.92 before). The field is turned by the estimate's level, so
  its heading is good to some 0.3 to 0.5 degree: a long flight through the tunnels can still stand over a
  metre off (1.33 m in one of three).
- **An inspection holds its frames' distance by the scan itself** (roadmap item 47; specification K132;
  [docs/missions.md](docs/missions.md)). A frame was taken where the planner had rested the vehicle, a quarter
  metre off its viewpoint, and at the ordered distance from the surface as the memory held it, up to half a
  metre off the truth: one flight of four round the object read 0.51 m off the distance at the 95th percentile
  against the acceptance's 0.5. The range to the object is now read on the last scan's own returns
  (`range_m` in `INSPECTION_FRAME`), and a vehicle that rested more than 0.25 m off the distance by it flies
  the viewpoint again, set where the range says the distance is (`INSPECTION_VIEWPOINT_AGAIN`), twice at the
  most. `tools/inspection_coverage.py` reads a frame's distance to the object and no longer to the strip of
  floor at its foot. In twelve inspections flown with it the frames stand within 0.18 to 0.31 m of the
  distance at the 95th percentile.
- **The flight supervisor holds the vehicle to a safety area** (roadmap item 44; specification K131;
  [docs/flight_supervisor.md](docs/flight_supervisor.md), "The Safety Area"). The failsafe ladder had every layer
  but this one, and the autopilot's geofence cannot be it: PX4 evaluates its fence on a global position, which a
  flight without GNSS has not. A scenario gives a box in the map's frame (`SAFETY_AREA_BOUNDS_M`); the supervisor
  reads the autopilot's own local position against it, whatever the planner believes, and declares the ladder's
  rungs with the ladder's numbers: outside the box the hover at once, outside for 5.0 s the landing where the
  vehicle stands (`FLIGHT_SUPERVISOR rung=N cause=area outside_s=S`; cause 6 in the state and at the station).
  The vehicle is back when it stands 0.10 m inside the boundary, the most its estimate wanders at a stand.
  Without the box nothing changes. The autopilot is not touched. Flown with a box that ends across a corridor
  before the goal, three flights a sensor set: the hover is declared within 0.06 s of the exit, the landing 5.0 s
  after it, the vehicle stops 2.8 to 3.3 m past the boundary on the lidar set (it leaves at 4 m/s and more) and
  within 0.65 m on the cameras, lands and disarms, no contact; and Urban five and five with the box of the whole
  location, where the area says nothing (`tools/injection_outcome.py` reads an exit).
- **The clearance laws read the memory's occupied voxels where the distance field read a contact that was not
  one** (roadmap item 47; specification K130; [docs/obstacle_mapping.md](docs/obstacle_mapping.md)). In a shaft's
  throat the vehicle crawled with the true body 0.45 m off the walls. Measured on 18 flights and seven replayed
  bags (`tools/memory_surface_gap.py`, `tools/true_pose_bag.py`): the 0.33 to 0.39 m between the truth and what
  the planner read are the distance field's conservative query (0.22 m: a body may not come within one voxel of
  an occupied voxel) and the voxel's own face before its surface (0.10 to 0.13 m); the memory's laying and the
  estimate are next to nothing. The laws of the motion under execution, of the route and of a vertical motion's
  column now read the occupied voxels themselves where the field's bound reads under the tube of the speed a
  contact is left at (0.075 m, 1 m/s), up to that tube: a body the voxels show clear is no longer driven at the
  contact's 0.27 m/s. The rollouts on the device keep the bound. The planner's track carries the body's
  clearance at the first constrained sample (`constrained_body_clearance_m`). Flown without a contact in 25
  flights (patrols, the object's inspection, the finals world's tunnels, the cave, Urban five and five): on the
  lidar's patrols the vehicle rests under the clearance laws 12.2 s a flight against 25.7 s before. What still
  slows a throat is recorded in the register: the rollouts read the bound, and the half metre the laws take for
  the estimate's height (K27) meets a throat's edge.
- **The lidar set holds an axis its scans do not observe by the forward stereo pair** (roadmap item 41;
  specification K129; [docs/localization.md](docs/localization.md)). In a level tunnel longer than the lidar's
  range the estimate slid along the tunnel on the rotors' drag (4.4 m in 26 s on one record). Three sources of the
  motion along such an axis were measured on records of the finals world's tunnels: the registration by the
  walls' relief and a camera looking down do not hold it, the forward stereo pair does. Where the camera block is
  mounted beside the lidar (`CAMERA_PROFILE=stereo_tof NAVIGATION_SENSOR_PROFILE=lidar`; `finals-axis` and
  `cave-axis` of `tools/world_series.sh`) the visual-inertial estimator runs beside the lidar-inertial one and
  its velocity of the body is taken along the degenerate axis in the drag's place: the slide is 0.23 m at the
  most on the records where it was 1.44 m, and 0.71 m at the most in five flights. A vehicle that carries the
  lidar set alone flies as before.
- **The inspection flies round a free-standing object, and a face is named in the command** (roadmap item 47;
  specification F26, F27, K128, F25, K110; [docs/missions.md](docs/missions.md)). An object the world does not hold
  is set down by the scenario at the launch (`SCENARIO_OBJECTS`), its place chosen by the truth
  (`tools/object_candidates.py`). `inspect ... D NX NY NZ` plans only the face that looks along the normal (by
  MAVLink the face is sent first, `MAV_CMD_USER_2`); without one every face is planned, and a viewpoint whose way
  is longer than the object's size is given up with its face, so a wall is no longer flown to from behind round
  the city. The inspection's survey reads frontiers in the ordered box grown by the distance alone, a viewpoint
  stands as low over a floor as the clearance law allows and never over the object itself. Round a box 3 x 4 x 3 m
  the side faces are covered 0.96 to 0.98 by the truth on both sensor sets; its top is not framed (the cameras
  look level).
- The repository has a DOI: every release from v0.10.0 on is archived on Zenodo as a version under
  [10.5281/zenodo.25420960](https://doi.org/10.5281/zenodo.25420960) (roadmap item 62, step 2); `CITATION.cff`
  carries it and the README its badge.
- **A rendered recording's RViz half turns with the vehicle and is drawn as the vehicle's camera looks** (the
  owner's request and choice of 2026-12-19; `scripts/recording_view_relay.py`, `scripts/rviz_recording_view.py`;
  specification K26): level along the vehicle's heading, from the vehicle onward, the vehicle's marker not drawn
  and the memory drawn as its voxels, where an orbit 45 m away that did not turn stood before. RViz's lens cannot
  be set and is a third as wide as the camera's, so the view stands 10 m behind the vehicle and draws nothing
  nearer than it ([docs/rviz.md](docs/rviz.md)). `RVIZ_VIEW=behind` (`tools/render_flight.sh`) draws the half from
  behind the vehicle instead, on the line of the Gazebo window's camera, `RVIZ_DISTANCE_M` from the vehicle (14 m
  unless set). The overlay's words stay in the picture's top left corner in both. A live recording and the
  debugging view are as they were.

## v0.10.0 (2026-12-19)

A stack watched by a process of its own, two missions more, and loops closed on the lidar. The flight's safety no
longer lives inside the processes it guards: the flight supervisor, a process of its own in Rust, hears the
planner, the offboard node, the obstacle memory, the estimator and the mission monitor and declares the failsafe
ladder's rung; a silent obstacle memory was a crash and is a landing (roadmap item 44; specification K104, K90,
K105). A ground station commands the vehicle through it, in standard MAVLink through the autopilot (item 59, stage
0; a scripted operator flies it, a station's panel is not built). On that interface two missions are ordered in
flight: a patrol, the operator's route flown lap after lap, and the inspection of an object, its measured surface
looked at from viewpoints at a set distance (item 47; F24, F25, R10, R11, K110). The lidar set closes loops beside
its filter and publishes its estimate in the obstacle memory's frame (item 41; K107, K116), and holds an axis its
scans do not observe by the rotors' drag weighed as it is carried, the outside level and the barometer (K70). The
simulator's fault relays are Rust (item 56; A16), the first echelon of the rewrite.

Beside it, what the missions and the set of flights found and what was repaired for it: a standing vehicle
commits its route on a world superseded a moment ago (K111); a lattice node keeps the envelope's margin under and
over the body (K112) and forgets the edges of a point it has left (K113); a vehicle without a route takes its
first one where the planner's two searches meet, within a bound (K115), and the route ends as near its goal as a
bounded search finds (K117); a straight leg from a hover is priced as it is flown (K119); a path retained while
its successor is sought follows its source in time (K120); the hold at a captured goal finishes the turn the
arrival began (K121, K126), and a vehicle held blind turns to where its route leaves (K122); a search does not
keep its anchor through a climb (K123); a tick that prepared too long starts its controller from a fresh input
(K124); the vertical part of a turn up is flown on the thrust above hover and a turn down is not charged it (K125,
K127); a reset the planner and the memory read differently no longer holds the navigation (K77); an operator's
command that comes before readiness is kept (K31); the simulated autopilot starts on the hover thrust of the
vehicle flown (K106). The whole set of flights is forty-three and is flown once before a release (A14). The pages
of `docs/` are a site with an `llms.txt`, and the README is the front page.

Validated on Urban Circuit Practice 01 (`environment-assets-urban-v1`) on the flight code of e40201f7 (the records
of 559a4333; only documents, tools that read flights and the version differ in the release commit), without GNSS, no static map, the clear
location, the imperfections profile on, the repository's defaults: the stereo set five of five, complete and
collision-free (r5583 to r5587), 1.296, 1.433, 1.351, 1.423 and 1.285 m/s (mean 1.358, above the target 1.16), the
true position 1.01, 0.31, 1.02, 1.07 and 0.94 m from the goal; the 3D lidar five of five (r5588 to r5592), 2.120,
1.990, 2.264, 2.295 and 2.389 m/s (mean 2.212, 3.0 percent under the target 2.28 and inside its allowance; the
register's table of attempts), the true position 0.59, 0.48, 0.81, 0.29 and 0.83 m from the goal. No attempt was
voided and no check failed. The other locations, on the same flight code, the set of forty-three flown once (r5550
to r5592, no contact, none annulled): the eighteen meetings with a walking body each with a positive stopping
margin (+0.46 to +2.44 m on the stereo set, +0.64 to +4.44 m on the lidar); the open sky's five 9.645 to 10.358
m/s (mean 10.144, fifteen goals of fifteen); one flight with the satellite signal lost for 90 s, three goals of
three inside two sigma plus 2 m (the first 3.10 m off against 4.86), 6.653 m/s; the open sky on the stereo set
alone 1.597 m/s, nine goals of nine; the cave world on the lidar three goals of three; the finals world on the
lidar two of three. The series is in `log/tools/release_v0100/series.txt`, the set's table beside it
(`full_set_series.md`).

The package version is 0.10.0. No recording and no post go with this release.

Known limits, each a row of `docs/technical_debt.md`: the lidar's Urban mean reads 2.212 m/s against R3's 2.28,
which a series of five does not tell from the 2.286 of the fifty flights before (the crawl and the rest at surfaces
carry a flight's mean); a patrol's later lap can read under its first by more than 3 percent where the vehicle
stands in a shaft's throat (one flight of three on the lidar after K127; the memory lays surfaces up to two voxels
from the truth); the finals world on the lidar reaches its goal in two flights of three, the third on the maze's
lower level, and on the stereo set, which with the cave is in no set since 2026-12-06, in one of five in v0.9.0;
the inspection is flown on one face of a wall, and a wall given as the object is planned from both sides once its
far face is seen; the lidar's loop closure corrects at a return, and a slip along an axis its scans do not observe
is carried until then; with the satellite signal lost the open sky's full set flies 2.2 to 3.5 m/s until the trust
returns; over the open sky without the signal no place is seen again; the camera set alone flies the open sky at
1.597 m/s, the pair's braking contract; no scenario flies a climb into a level leg under a ceiling at K127's bound;
the stereo set passes over a walking body blind (the least stopping margin of its nine meetings +0.46 m); the stack
does not read the surfaces between its airframe (0.39 m) and its body's model (0.9 m); a vehicle that holds a route
does not look for a shorter way through a detour; a goal reached is held where the vehicle stopped, a wall's
clearance included; the stack as PX4's own mode stays a flag; the vehicle is commanded by a scripted operator, a
station's panel is not built; the safety area is decided and not built, and whether the safety filter is built is
not decided; CI runs neither the replay of the kept bags nor a flight.

The goals of 2026-12-07 and 2026-12-18, on main from v0.9.0 to this tag:

- **The whole set flown once on this section's flight code** (specification A14; `559a4333`, 2026-12-19, the flight
  code of K127): forty-three counted flights, r5550 to r5592, none annulled, no contact. The eighteen meetings with
  a walking body each with a positive stopping margin (+0.46 to +2.44 m on the stereo set, +0.64 to +4.44 m on the
  lidar); the open sky 9.645 to 10.358 m/s (mean 10.144), with the satellite signal lost three goals of three inside
  their bounds, on the stereo set alone 1.597 m/s; the cave on the lidar three goals of three; the finals world on
  the lidar two of three (the third on the maze's lower level, the register's row); Urban five and five, every goal
  within 1.07 m by the truth, the stereo set 1.358 m/s (the target 1.16) and the lidar 2.212 (the target 2.28: a
  row of the register's attempts; a series of five reads within 0.07 m/s of its code's mean).
- **The owner's decisions of 2026-12-18, recorded in the roadmap.** Items 44, 46 and 52 are reworded: the safety
  filter is built only if a measurement over the kept flights shows what it would have corrected
  (`tools/safety_filter_need.py`: the barrier crossed without a contact in 0.25 percent of the time of 809
  flights, and negative before each of the 16 contacts in flight; in the nine of them with the planner ticking
  the memory held the surface; to build or not is not decided); the safety area is checked by the flight
  supervisor on the autopilot's local position; the sensors' synchronisation moved to item 27; the replay gate's
  bags are to be published as a release of their own and CI's short flight is to be flown on the CPU engine or
  closed by a measurement; the rules that never acted in the kept flights are to be counted and only those
  switched off. Item 47: no demonstration video of the patrol or the inspection; a mission's video waits for the
  following of a person and a mission ordered in the station's panel.
- **The patrol's laps are read by the owner's measure of 2026-12-18** (specification R10): a later lap is not under
  its first by more than 3 percent, and a first lap from a map is compared with an excursion through unseen space
  left out; until then the measure read "not under the first lap's".
- No path of the development host stands in the tracked tree: the tools that read heavy data take its directory
  from `DRONE_GAZEBO_HEAVY_DATA_DIR`, and the documents name it by that variable.
- CI: the arm64 job builds the onboard image alone, up to three times, before its tests (a mirror's `apt-get`
  failed one run in ninety-five); the onboard build tests the flight supervisor before the package and keeps the
  checkout's lock file.
- Tools that read flights, each with its row in `tools/README.md`: `slow_clearance.py` (the true body's clearance
  where the vehicle crawls, beside what the memory gave the planner), `survey_choices.py`, `host_pressure.py`,
  `brake_lead.py`, and for the lidar set's loop closure `tools/lio/closure_gates.cpp` with its readers,
  `closure_replay_error.py`, `survey_closures.py`, `weak_axis_slides.py` and `drag_offset_truth.py`; the package's
  `plane_normals` (the planes of the memory's surface, roadmap item 64).
- The guide's six steps are on this section's code (`docs/guide/`): the flight supervisor, its ladder and the
  station's interface in the step on safety, the replay gate and the Rust checks in the step on testing, where a
  mission's mode and a process of its own go in the step on extending.
- The README opens with twelve seconds of a flight (`docs/media/flight_hall.gif`, r4287 on the stereo set, real
  time: the world and the camera's frame beside the obstacle memory and the route); the site shows it too.
- **A documentation site** (roadmap item 62, step 3): the pages of `docs/` and the README rendered on GitHub Pages at
  every push of `main`, with a sitemap and an `llms.txt` for assistants that read sites (`tools/docs_site.py`,
  `.github/workflows/pages.yml`).
- The README is the front page and no longer the manual: what the stack is, the recording, the measured figures,
  the quick start, the invariants and the index, 220 lines for 852. Its long sections moved as they were into
  `docs/commands.md`, `docs/build_system.md`, `docs/flight_speed_profile.md`, `docs/spectator_demos.md` and
  `docs/integration_notes.md`; the ordinary flight's description into `docs/overview.md`.
- The weekly pruning reaches the host's heavy data directory (`DRONE_GAZEBO_HEAVY_DATA_DIR`,
  `scripts/prune_sim_logs.sh`; `--heavy-only` for a host's timer): a directory there with a `.keep` at its top
  stays, everything else older than a week goes. Until now nothing outside the repository was ever pruned, and the
  development host's data disk filled with 836 GB of bags.
- The acceptance flights of the supervisor, the lidar's loop closure and the mission modules on their last flight
  code (2026-12-17 and 18): the patrol, the inspection, the injection matrix, the tunnels, the cave, the surveys
  and Urban five and five, recorded in the roadmap's items 41, 44 and 47 and in `docs/missions.md`.
- The heading a blind vehicle turns to for its way out is not kept as the heading of its arrival (specification
  K126). On the stereo set a vehicle blind for a fraction of a second at its goal finished the arrival turned
  away from what it had come to face: three inspection frames of 42 (r5510, r5511).
- A turn into a climb or a descent is taken at a speed its vertical part can be flown at (specification K125).
  The curvature law gave every turn 4 m/s^2; the vertical part has only the thrust above hover, 1.4 m/s^2
  guaranteed. A patrol flight on the lidar bent from level flight up a shaft at 2 m/s, went 1.6 m past the
  bend, and a rotor touched the shaft's wall under the brake (r5446).
- A turn down is not charged the thrust above hover (specification K127). The law above bounded the vertical
  part of every turn by 1.4 m/s^2; that is what a turn up has, while a turn down is flown on less thrust than
  hover and is now bounded by the vertical acceleration the horizon plans with, 3 m/s^2. Read on fifty lidar
  flights of Urban, article by article (`tools/speed_budget.py`): with the law above the curvature limit bound
  13.6 s a flight more and the cruise was 0.12 m/s slower; a commanded descent of 2 m/s^2 is flown at 2.2 or
  more, a commanded climb at 1.2 at the median (`tools/vertical_response.py`); replayed on the lidar bag of the
  gate the laws admit 2.05 to 2.13 m/s at the mean against 1.89 (`tools/law_admits.py`).
  Flown after it: three Urban flights on the lidar (r5544 to r5546, 2.368, 2.501 and 1.929 m/s) and three patrols
  through the shaft of r5446 (r5547 to r5549), no contact; the cruise is back at 33.0 s a hundred metres from
  34.7. One of the three patrols read two later laps under its first by more than 3 percent, on a stand of 18 s
  in a shaft's throat (the register's row on the holds at surfaces; `docs/missions.md`).
- A planning tick whose preparation took longer than half its execution input's age limit starts the controller
  from an input captured afresh (specification K124). A route pending activation is recertified in every tick,
  and on a 200 m route from a prior map that took 170 to 184 ms: every horizon was refused as planned from a
  stale input, and a patrol flight stood 33.5 s at a patrol point with its route home certified (r5444).
- A route search's start no longer keeps the anchor it was seeded with through a climb (specification K123).
  A search that took 27 s from a prior map was anchored on the ground before the take-off and kept that node
  0.8 m under the hover; its first route began with the way back down to it, and a patrol flight on the lidar
  followed it into the floor of the start hall (r5396). A drift still keeps the anchor; three quarters of a
  vertical step does not.
- A vehicle held blind before what it faces turns to where its route leaves (specification K122). On the stereo
  set a silent patch of a wall close ahead stops the vehicle, and the hold that follows withheld the route from
  the gaze as well: it faced the wall on for up to 30 s with its route leading away, and a goal inside the 2 m
  radius was captured meanwhile from 1.0 to 1.9 m off (r5371, two inspection frames 2.3 and 2.4 m from the
  surface for 1.5). The time at rest that ends an approach now counts from the end of a turn.
- The hold at a captured goal finishes the turn the arrival began, and an inspection's frame waits for it
  (specification K121). The capture ended the planned horizons and the gaze with them, so the heading stayed
  where the capture found it: flown on straight legs of 2.5 m, an inspection took 42 frames of 64 with the
  heading over 20 degrees past the surface and covered 0.888 of it (r5318). The hold now names the heading
  the gaze was turning the vehicle to and the offboard closes it at the gaze's rate; the frame is taken at
  rest and within 10 degrees of facing the surface, or after five seconds.
- A path retained while its successor is sought follows its source in time (specification K120). The supervisor
  rebuilt the retained path at every controller tick, 20 ms, and read its source in whole control intervals of
  50 ms: no whole interval ever passed between two ticks, so the source's first control was flown for as long as
  the retention lasted. A path retained 0.4 s after a start from rest kept accelerating for a second, 1.7 m/s
  down off a level route, and the vehicle struck the base of the start hall (r5317). The continuation now takes
  each control as its interval's share of the two the source holds across it.
- A straight leg begun from a hover is priced as it is flown (specification K119). The flight time model held a
  segment's cruise at the faster of its two end speeds, so a candidate of two points begun at the hover's drift
  along it and ended at a stop was priced as flown at the drift: 2.5 m at 98.8 s, where the same leg from rest is
  1.4 s. The refinement's way round then ranked under the straight line, and three in ten of the inspection's legs
  planned with such a drift began on routes of 6 to 17 m; on three of them a vehicle passed 0.58, 0.52 and 0.78 m
  from a wall (r5313, r5314, r5316). A segment now accelerates to the peak its length allows above both end speeds
  and brakes. The ranking by the mean of the clearance factor (K118), set the same day on a reading of those
  routes the record refuted, is withdrawn: a segment is ranked whole by its worst sample as before.
  `tools/leg_routes.py` counts a flight's short legs that began on a long way round and the drift they were
  planned at; `tools/snapshot_grid.py` turns a run's snapshot of the memory into the planner probe's grid, and the
  probe takes a chain of goals and a drift.
- The lidar-inertial estimator no longer falls behind along a tunnel's axis by the weight of the rotors' drag
  (specification K70). The drag's velocity was fused with a deviation that grew with the speed of the reading
  itself, so a reading was trusted the more the lower it was, and the readings scatter a metre a second and more
  scan to scan: in a bare level tunnel flown at 4 to 5 m/s two low readings moved the position 0.65 and 1.62 m back
  in a scan each, the estimate ended 6 m behind and the goal was acknowledged 5.94 m from it (r5271). The deviation
  is now taken by the speed the axis is carried at. On the record of the same tunnel flown again (r5274) the
  estimate's 95th percentile is 0.47 m where it was 8.71 m.
- A reset of the autopilot's estimate that the planner reads as a new frame and the obstacle memory does not no
  longer holds the navigation for the rest of the flight (specification K77). The two take the decision each from
  its own receive interval, and a planner callback that came 0.2 s late at the autopilot's alignment read a new
  frame where the memory read centimetres: the planner waited for a memory lineage that never came, and a vehicle
  hovered over its start (r5250). `ObstacleMemoryStatus` now carries the autopilot's reset counters the memory had
  seen when it posed the update's newest scan; a status of the lineage held at the reset with the reset's counters
  is the memory in the same frame, and the planner takes the navigation back in the world it holds.
- The first route to a goal no longer ends on the first node the search expands inside the goal tolerance
  (specification K117). That node lies at the tolerance's edge, up to 2.0 m from the goal, and nothing looked for a
  nearer end afterwards: a survey's vehicle rested 1.67 m from a vantage and the vantage was acknowledged 2.36 m from
  it by the truth. The feasibility search goes on from that node toward the goal's anchor for at most 256 expansions
  and ends on the goal by a connector that clears, on the anchor, or on the nearest node it expanded inside the
  tolerance. `tools/route_ends.py` reads where the routes to each goal ended.
- `tools/flight_sweep.py` counts a row of refused stops over a moving vehicle's refusals no more than two seconds
  apart: stops refused to a vehicle at rest, minutes apart, read as rows of 5 to 11 in surveys that stand at their
  vantages.
- The meeting of the planner's two searches is bounded (specification K115): the session's descent ends at a
  deadline and a feasibility call gives its meetings half of the call at the most. Over labels a backlog of repairs
  had left stale the descent ran to its node budget twice a call and returned nothing; the call took the update and
  the session's reserve, the session repaired nothing, and a patrol's vehicle stood 209 s at a lap's start with the
  forward search 3.3 m from its goal (r5179). Replayed on that flight's bag the objective has its route within 3.7 s.
- On the lidar the published estimate's frame is the obstacle memory's (specification K116). An accepted loop
  closure sends the frame so that the newest keyframe stands against the first keyframe laid
  near it as the pose graph has the two, that one where it was laid; what the graph has taken off a stretch flown
  blind is added and not followed. The frame followed the graph's newest node before, and the graph shares a loop's
  error out over keyframes whose scans the memory already holds: a patrol's later lap was published a voxel beside
  the first lap's laying, the memory held a wall twice, routes already flown were revoked and the vehicle stood
  (three later laps of sixteen under their first, r5157, r5164, r5168). Replayed, the share of a later lap laid half
  a voxel or more from the first falls from 0.58 to 0.19, with no false closure on seven records; flown, a later lap
  is laid 0.05 to 0.07 m from the first at the median (0.06 to 0.29 m before). The same rule on the stereo set was flown
  twice and taken off: the error against the truth doubled and the laps were laid no nearer (r5180, r5182).
  `tools/lap_shift.py` measures that shift from a replay or a flight.
- A vehicle without a route takes its first one where the planner's forward and backward searches meet
  (specification K115). Each search is best-first by the straight line and opened everything cheaper by it before
  the nodes beside its far end, which the other search had labelled long before: a patrol's vehicle stood 37 to
  138 s at a lap's end before a route came (r5139, r5143, r5146), and the lap fell under the first one. The
  feasibility search now joins its chain to the D* session's descent from the first node both have labelled, and
  that descent goes round a label a change left stale, where the walk down the labels circled while the session
  reported its search complete. Replayed on two flights' bags every objective has its route within 4.0 s (61.9,
  62.0 and 65.7 s in the flight). The planner's line counts the joined routes (`feasibility_meetings`).
  Flown (`ec3fc4bf`, 2026-12-12): the patrol on both sensor sets, without a map and from one, eight flights that
  count, no contact, no lap waiting more than 8.7 s for a route; three later laps of sixteen still read under their
  first by 2.0 to 7.9 percent, on the vehicle's stands beside surfaces. Urban five and five: ten goals, no contact,
  the stereo set 1.372 m/s and the lidar 2.396. A flight that starts from a map still waits for its first route,
  40 s on the lidar. `tools/patrol_laps.py` prints the seconds a lap stood and had nothing to execute.
- An operator's command that reaches the mission monitor before the mission is ready is kept, the newest one, and
  taken at readiness (specification K31). It was dropped without a line while the flight supervisor answered the
  station that it was accepted: a patrol sent while the planner sought its first route flew the scenario's own goal
  and landed there (r5140).
- A lattice node that comes to stand elsewhere than it stood forgets the edges priced for the point it has left
  (specification K113). A node moved off its canonical point by evidence returned to it when the evidence left the
  memory, and its edges kept the prices of the old point until a candidate's sweep refused them one by one.
  `tools/route_waits.py` reads the wait for a first route, objective by objective, from a flight's or a replay's log.
  `tools/bag_head.py` writes the first seconds of a bag whose recorder was killed as a closed bag a replay can play.
- A lattice node the planner places along the vertical keeps under and over the body the margin the envelope keeps
  beside it, 0.27 m (specification K112). A node whose own point lay in a floor was moved to the nearest clear point,
  the body 0.02 m over the floor's voxels, and a route through such nodes ran as cheap as one a level higher: a
  vehicle followed its route down to the floor of a tunnel three metres high and a leg met it (r5111, a contact;
  the dives of r4491 and r4496 ran at such heights too). No node is placed up off a floor any more.
  `tools/memory_grid.py` writes a bag's obstacle memory as the planner probe's grid.
- Flown with the rule above and the estimator's two below (`55b58954`, 2026-12-10): three surveys of the finals
  world and two of the cave on the lidar with the loop closure acting, every one ended and home at its first
  attempt, no contact, no closure wrong among 777, the estimate's 95th percentile 0.11 to 0.54 m (r5004's had been
  3.44), one of them carrying the sloped tunnel's axis through runs of 44 and 15 s; the finals world's tunnels two
  goals of three (the third on the lower level, the register's maze); Urban five and five, the stereo set 1.369 m/s
  and the lidar 2.339.
- The lidar-inertial estimator holds an axis its scans do not observe by two more things (specification K70). A
  scan after one that left an axis to the IMU takes no outside level: the autopilot's level rests on the velocity
  the estimator gives it, and along a tunnel's axis it ran 1 to 2.4 degrees off, which left the estimate 5 m/s slow
  and 80 m behind a vehicle running down a sloped tunnel (r5112, a contact). And a degenerate axis that climbs takes
  the barometer's height along itself. Replayed, that flight's record ends 4.8 m off at the most and the stand of
  107 s in the same tunnel (r5004) 3.9 m against 8.3; `tools/lio/carried_axis_truth.py` measures the level, the
  barometer and the drag against the truth.
- A scan after one that left an axis to the IMU takes the outside level about that axis alone (specification K70).
  With no outside level at all the estimate's level turned 0.9 to 2.2 degrees about a tunnel's axis within eight
  seconds, the gravity that leaked went into the accelerometer's bias, and a turn of the heading at a stand laid
  that bias along the unobserved axis: a survey's estimate slid 1.2 to 1.7 m down the finals world's sloped tunnel
  (r5191, 1.84 m at the flight's 95th percentile). Replayed on that record the 95th percentile is 0.32 m against
  1.29; `tools/lio/replay_level.py` reads a replay's level against the truth.
- **Two more missions on the same core: a patrol and the inspection of an object** (roadmap item 47; specification
  F24, F25, R10, R11, K110; [docs/missions.md](docs/missions.md)), both ordered in flight through the flight
  supervisor's interface. The patrol flies the operator's route lap after lap as the mission monitor's goals: three
  laps on Urban on both sensor sets, also from an earlier flight's map, with no contact and every goal within 1.6 m by
  the truth; a later lap is not always as fast as the first. The inspection surveys the box the operator names, then
  flies viewpoints at the ordered distance along the normals of the measured surface and logs a frame at each: on one
  face of a wall it covered 0.90 to 0.99 of the truth's surface on both sets, within 0.5 m of 1.5 m and never under
  the clearance law. `tools/patrol_laps.py` and `tools/inspection_coverage.py` read the flights;
  `tools/inspection_plane.py` measured the wall's plane before the mission was built.
- A standing vehicle commits its route on a resident world superseded by one of the same source at most a second
  newer (K111): the first patrol had stood 20 minutes at its goal with no route, every commit refused.
- A landing moved to a level patch was measured over 440 landings and is not built (K109, `tools/landing_patch.py`).

- **The lidar set closes loops** (roadmap item 41; specification K107): an old keyframe within the drift's bound of
  the estimate, registered scan to submap by the estimator's own registration, gated on figures read from seven
  recordings before any code (no place taken for another among 14 000 stress pairs), the agreement of two old
  keyframes, a pose graph with the heading, the published estimate following it at bounded rates. On the
  recordings' replays the 95th percentile of the estimate's error falls from 0.95 to 1.70 m to 0.16 to 0.53 m; four
  surveys flown with it hold 0 or 1 displaced sheet a map where the surveys before held 1 to 11, and no closure was
  wrong. A slip on an axis the lidar cannot observe is carried until the next return.
- The manager of estimators was measured and is not built (K108): on the recording with both sensors the lidar
  estimate is never the better by enough to pay for a switch.
- The brake at the satellite signal's loss was read on its recording: the estimate's lead there is its own
  integration's; the stereo estimator's frame line carries its velocity, roll, pitch and accelerometer bias
  (`tools/brake_state.py`).

- **The whole set of flights is forty-three and is flown once** (specification A14, the owner's decision of
  2026-12-06): a repair found in it is followed by the flights of that repair and not by the set again; the cave and
  the finals world on the stereo set are in no set; the tunnels on the lidar fly three flights a group
  (`tools/fix_series.sh`). An early end of a flight "for no progress" was measured and not built
  (`tools/progress_stall.py`).
- **Security.** Private vulnerability reporting is on for the repository and is the way `SECURITY.md` names. The
  repaired injection of v0.6.0 to v0.8.0 has its advisory, GHSA-x445-m83f-96x7. `scripts/render_flight_video.py`
  warns when the world's file is no longer the one the flight's manifest recorded, and renders. `SECURITY.md` says that a
  reporter is credited by the name they give, unless they ask not to be named.
- **Roadmap.** The Rust rewrite planned in echelons with the condition that the new code is no less performant
  (item 56; the numerical core in no echelon for now); planes as a second layer from what was measured (item 64);
  the licences of the candidate detectors and how a model is kept (item 50).
- **The simulator's fault relays are in Rust** (roadmap items 56 and 52; specification A16): the package
  `drone_fault_relays` replaces `scripts/imu_stream_faults.py`, `gnss_fault_relay.py` and
  `camera_stream_faults.py`, with the same arguments, files and, for a seed, the same schedules byte for byte;
  measured no worse than the Python relays in every figure (`tools/relay_jitter.py`), and flown (the open sky
  with the signal lost, Urban five and five: no contact, no failed check). The Rust toolchain is a layer over the
  dev image (`scripts/build_dev_rust_image.sh`, `drone-gazebo-dev-rust:latest`), which is now the container's
  default; the gate and CI check the Rust code (`make quality-rust`). Third-party crates: rclrs and ros-env
  (ros2_rust, Apache-2.0), gz-msgs and gz-transport-sys (eduidl/gz-rs, Apache-2.0), libc and sha2 (MIT or
  Apache-2.0). `tools/series_means.py` reads the mean of every kept series of a group.
- **What of the worlds may be redistributed, and who else could fly them** (roadmap item 57, stage 0): every
  model the four flown worlds load is under CC-BY-4.0 or CC0-1.0, at its recorded version
  (`tools/world_licences.py`, `docs/environment_candidates.md`); the licences of the four models the preparation
  downloads from Fuel are recorded (`environments/licenses/visual_dependencies.json`). AvoidBench and FlightBench
  read whole (`docs/related_work.md`); thirteen other stacks weighed by their READMEs, none flying the worlds as
  it is.
- **The flight's safety lives in a process of its own** (roadmap item 44; specification K104, K90, K105): the
  flight supervisor (`flight_supervisor`, in Rust: rclrs and the `mavlink` crate) hears the planner, the
  offboard, the obstacle memory, the mission monitor and the position source and declares the failsafe ladder's
  rung; the offboard executes it and reads the supervisor's own silence as the same rungs. Measured by killing
  and hanging each process in flight, before and after (`tools/injection_outcome.py`): a silent obstacle memory
  was a crash and is a landing; a hung mission monitor was noticed by nobody and is a landing; a crashed planner
  or monitor no longer takes the launch down. The supervisor never arms and commands the autopilot no mode; what
  only the autopilot can close (a lost offboard, a lost agent) is its own failsafe landing, as before
  (`docs/px4_parameters.md`, the register).
- **A station commands the vehicle through the supervisor** (roadmap item 59, stage 0;
  `docs/supervisor_interface.md`): MAVLink 2 through the autopilot, the common message set and no dialect; a
  new goal, a stop, a landing and a return home, each acknowledged; the mission's events as `STATUSTEXT`. A
  station heard once and silent for the autopilot's `COM_DL_LOSS_T` turns the mission home, and so does the main
  battery (the supervisor's decisions now). `scripts/mavlink_station.py` is the scripted operator of the flights.
- **A landing stands on a slope** (K105): the thrust goes to its floor once the body has stopped turning as well
  as descending; a landing on a ramp of 13 degrees went over before it.
- The operator's channel and the mission's events are reliable and transient local at every publisher: the
  supervisor's commands and the heat events' two publishers were refused by the subscriptions before.
- The supervisor stops watching the mission monitor after the landing it reported with the vehicle disarmed: the
  monitor ends with its mission, and its process sometimes takes seconds to go.
- **The simulated autopilot starts on the hover thrust of the vehicle flown** (K106): 0.78 with the lidar, 0.72
  without, against the airframe's 0.60. The position controller's change to its own estimate fell in the plan's
  first second and left its integrator charged downwards; a lidar vehicle sank from its takeoff onto the pad.
  `tools/hover_thrust_switch.py` reads the charge from PX4's log.
- **Measured: two flights at once on one host** (roadmap item 36; a measurement, no acceptance rule changed). A
  flight's container takes network and IPC namespaces of its own on request (`FLIGHT_NAMESPACES=private`), which
  lets two stacks fly from two checkouts on separate halves of the cores without hearing each other. Two free
  flights at once are not the flights they are alone (eleven of twelve do not count by A7); two flights under the
  step controller are, and a pair doubles the stepped footing's throughput, which still stays under one serial
  flight (0.61 simulated seconds a wall second against 1.0 on the lidar, 0.40 against 0.8 on the cameras).
  `tools/flight_measures.py` prints a flight's row. The step controller no longer waits for the autopilot's IMU
  stream, which under a paused clock stands up to a whole step behind (K53; the stepped footing had stopped
  stepping).

## v0.9.0 (2026-12-06)

One vehicle for every world, and a stack watched from outside. The caves and the open sky are flown by one launch: no
world names a kind of space, and the lidar reads from every scan whether the sky is open over the vehicle (roadmap
item 45; specification V3, K75, K76, K85, K88). The stereo estimate closes loops over a pose graph of its own (item
41, stages 1 to 4; K92) and says how far it may have drifted (K95). The first layers of safety that need no hardware
stand round the stack (item 44): a law for a slow computer (K89), a failsafe ladder (K90), and the stack as a mode of
PX4's own, behind a flag (K91). Roadmap item 43, the work of the forks (the findings are naipi11's), is closed, all
seven points: a flight whose autopilot exited is void, a passage the planner's detour budget did not reach is no
longer closed to a vehicle without a route (K96), the self filter's 0.9 m measured and explained (K97), a refused
commit says why, the cleanup and the flight lock keep one checkout's flights apart. The heading turns to a body the
vehicle has not read (item 21, K87), and every one of the eighteen meetings with a walking body has a positive
stopping margin (one of eighteen was -0.47 m in v0.8.0). The repository is built and tested on GitHub at every push,
on x86-64 and on arm64 (item 46), and has a guide in English with a map of the architecture (item 49) and a citation
file (item 62).

Beside it, what the full set of flights found and what was repaired for it: the offboard's own brake asks a
deceleration and nothing behind the vehicle, carries the vehicle's height and backs off to where the brake began
(K98); a vehicle that waits holds one place (K99); a vehicle that speeds up settles on its reference speed (K100); the
stereo depth no longer lays a surface behind a near one (K94); without the satellite signal's trust the open sky's
full set flies what the stereo pair's range admits (K102), and the camera estimator holds its velocity there by the
rotors' drag read at the centre of mass (K101, K103); a flight whose simulated autopilot lost its IMU stream is void
(A15).

Validated on Urban Circuit Practice 01 (`environment-assets-urban-v1`) on the flight code of b230d1d5 (the records of
0d832bd4; only documents and the version differ in the release commit), without GNSS, no static map, the clear
location, the imperfections profile on, the repository's defaults: the stereo set five of five, complete and
collision-free (r4877 to r4881), 1.212, 1.405, 1.293, 1.364 and 1.403 m/s (mean 1.335, above the target 1.16), the
true position 0.18, 0.56, 1.05, 0.96 and 0.30 m from the goal; the 3D lidar five of five (r4882 to r4886), 2.457,
2.659, 2.035, 2.679 and 2.410 m/s (mean 2.448, above the target 2.28), the true position 0.38, 0.18, 0.97, 0.24 and
0.75 m from the goal. No attempt was voided and no check failed. The other locations: the set of fifty-seven flights
was flown whole on the flight code of 76575209 (r4789 to r4845, no contact), and after the two repairs made since
(K102, K103, both in the camera estimator's node and the hybrid profile's wiring) every group that executes them was
flown again on the release's flight code (forty flights with the Urban ten, r4869 to r4908, no contact): the nine
meetings of the stereo set +0.12 to +2.16 m; the open sky's five 9.717 to 10.329 m/s (mean 10.177); three flights with
the satellite signal lost, nine goals of nine inside two sigma plus 2 m (the first goals 4.03, 1.69 and 4.42 m off
against 5.07 to 5.09), 6.636 to 7.133 m/s; the open sky on the stereo set alone 1.567 m/s; the cave world on the
stereo set two goals of five, the finals world one of five. On 76575209 stand the lidar set's nine meetings (+0.34 to
+2.36 m), its cave (four goals of five) and its finals world (four of five). The series is in
`log/tools/release_v090/series.txt`, the set's table beside it (`full_set_series.md`). The package version is 0.9.0.
No recording and no post go with this release.

Known limits, each a row of `docs/technical_debt.md`: with the satellite signal lost the open sky's full set flies 2.2
to 3.5 m/s until the trust returns, and the first goal after the loss stands 1.7 to 4.4 m off inside a bound of 5.1 m,
the least margin 0.67 m (the unaided estimate leads the truth through the brake at the loss; why is not found); the
cave world on the stereo set reaches its goal in two flights of five within the 900 s and the finals world in one, the
finals world on the lidar in four; the lidar set has no loop closure, and one cave flight of five acknowledged its
goal 2.01 m off (the radius 2.0); the stack does not read the surfaces between its airframe (0.39 m) and its body's
model (0.9 m); a vehicle that holds a route does not look for a shorter way through a detour; the stereo set's pass
over a walking body's head is thin (+0.12 and +0.17 m of stopping margin at the least); two cells of a body's trace
stood past the moving layer's life in one meeting of nine, not read to their cause; over the open sky without the
satellite signal no place is seen again and no loop is closed; the stack as PX4's own mode stays a flag (the stereo
set acknowledged two goals of five 2.2 m off through it); the camera set alone flies the open sky at 1.567 m/s, the
pair's braking contract; the lidar set's meetings, cave and finals world were flown on the code before K102 and K103,
which they do not execute; CI runs neither the replay of the kept bags nor a flight.

The goals of 2026-11-20 and 2026-11-29, on main from v0.8.0 to this tag:

- **A run's manifest is data and never the container's shell** (`scripts/render_flight_video.py`): the render of a
  flight took the world's path from the run's `manifest.json` without the reader's schema check and put it, with the
  run's directory, into the text of `bash -lc` in the simulation container (privileged, the host's network, the
  repository mounted for writing), so a run directory brought from elsewhere whose manifest named `x.sdf ; command`
  ran the command. In every release from v0.6.0 to v0.8.0; `tools/render_flight.sh`, which renders the flight it has
  just flown, was not a way in. Every value now reaches the container as an argument of its own, the manifest is read
  through `runtime_manifest.read_manifest`, and a world that is no path inside the repository is refused. Reported
  privately by Ugur Celik (ucsurf), whose report named the place and the way; the repair is this repository's.
- **The camera estimator reads the rotors' drag at the centre of mass** (specification K103): the accelerometer
  stands 0.048 m under the centre of mass and 0.018 m behind it (the lidar's mass), and while the attitude swings the
  angular acceleration across that lever read as an acceleration across the rotor axis, which the drag's fusion
  took for a velocity (2.2 to 2.6 m/s from the true one by the root mean square through a swing of the pitch of 20
  degrees at 1.2 s, 0.6 to 0.9 with the lever's share taken out).
  The weighing of the readings beyond 0.5 m/s^2 turned that into a bias: 0.9 to 1.7 m/s under the truth through the
  swing the lidar set makes where its leg turns down with the satellite signal lost, and the estimate fell 4.3 to
  5.9 m behind in eight seconds (r4846 to r4848; one goal 0.06 m beyond its bound). The lever's share is now taken
  out of the reading (`accelerometer_from_mass_centre_frd_m`, the airframe's, from its masses). Found on a recorded
  flight (r4867) and PX4's logs of four; `tools/drag_lever.py` fits the lever and weighs the reading as the
  estimator does, `tools/unaided_error.py --between` reads the error's step between two moments. The change moves
  every frame's update, so the camera set's kept bag of the replay gate is flown again on it (r4868 in the place of
  r2944, specification K62). Flown on `0d832bd4`, 40 flights without a contact (r4869 to r4908; the table is
  `log/tools/efs/stage4/series.md`): three flights with the signal lost hold nine goals of nine inside their
  bounds (the first goals 4.03, 1.69 and 4.42 m against 5.07 to 5.09 allowed), and the groups that execute the
  estimator stand where they stood (Urban 1.335 and 2.448 m/s, the open sky 10.177 and 1.567 m/s, the nine
  meetings on the cameras +0.12 to +2.16 m, the cave's cameras two goals of five, the finals world's one). What
  stays is the estimate's lead from the brake at the loss of the signal (1.2 to 4.1 m ahead before the first
  goal, its least margin 0.67 m): the register's row.
- **Without the satellite signal's trust the open sky's full set flies what the stereo pair's range admits**
  (specification K102): on that set the lidar navigates and admits 13 to 14.6 m/s on the leg, while the position is
  the stereo estimator's with the satellite signal. Without the signal the estimate stood 19.4 m off within ten
  seconds of the loss, and of ten flights with the signal lost for 90 s two lost the vehicle on a dead-reckoning
  descent 16 to 18 m from where the estimate stood (r4436, r4827) and one met an object (r4536). While the signal it
  is given is not trusted the estimator now publishes the pair's guaranteed range (`unaided_range_topic`,
  `unaided_range_m`), and the lidar's planner reads it as its bound along the heading: the vehicle brakes to 3.2 m/s
  within three seconds of the loss and has its speed back when the trust returns. Three such flights (r4846 to r4848):
  the estimate 0.3 to 3.0 m from the truth over the first 40 s of the loss and 5.0 m at the most, no vehicle lost,
  eight goals of nine inside two sigma plus 2 m and one 0.06 m over it (the register's row); 6.8 to 7.1 m/s at the
  flight's mean (7.5 before). The open sky with its signal 10.155 m/s over five flights (r4849 to r4853), one of them
  braked once for a step of the fix that withdrew the trust for 5.5 s; Urban five and five without a failed check,
  1.337 m/s (r4854 to r4856, r4860, r4861) on the stereo set and 2.209 m/s (r4862 to r4866) on the lidar.
- **The meetings' measure reads a walking body where it was** (`tools/body_encounters.py`,
  `tools/encounter_timeline.py`): the truth of a body is written every 0.14 to 0.16 s and the vehicle's every 0.02 s,
  and the measure took the body's place from the row after each of the vehicle's samples, up to 0.18 m further along a
  walk of 1.2 m/s; the distance fell in steps and the closing speed over a half second read up to 0.36 m/s fast. The
  place is now read between the two rows. The one negative margin of the full set on 6bb3646b was that reading (r4795:
  −0.01 m at a closing speed read as 1.60 m/s where the two closed at 1.38; +0.17 m); the eighteen meetings moved by
  −0.04 to +0.21 m, and the side meeting the look above was written for stays under nought (r4754: −0.12 m, −0.38 as
  read then).
- **The heading turns to what steps unread beside the way** (specification K87): the stereo pair sees 60 degrees
  either way, the thermal core that tells a body from a wall 28.5. A body that stepped out from behind a corner
  6 m off and 53 degrees to the right was, for the 1.5 s the pair read it, a cluster seen to step and no body:
  swept, never looked at, and the vehicle crossed its line 1.2 m before it (r4754 of the full set on 931bb194:
  the stopping margin -0.38 m, no contact). The memory now names the places of such clusters that the core's
  frame does not hold (`unread_places` of `MovingBodyEvidence3D`), and with no body read before to look for the
  heading turns to the nearest within 10 m, by the rule and inside the bounds of the look at an unseen body.
- **The camera estimate holds its velocity at the open sky's speed with no satellite fix** (specification K101):
  the estimator fuses the rotors' drag as a velocity (K21), and left out every reading beyond 0.5 m/s², the drag
  of 4.2 m/s, as the ground's or a collision's. At 13 m/s over the open sky the velocity between the filter's
  visual updates was therefore the IMU's alone, and with the signal lost for 90 s the first goal stood 15 to 21 m
  from the truth in four flights of five (r4437, r4536, r4596, r4660). Such a reading is now read as the drag of a
  fast flight when it agrees with the estimate's own velocity, with the coefficient and the deviation measured at
  9 to 17 m/s on seven flights (0.109 1/s, 0.26 m/s²; `fast_rotor_drag_1ps`, `tools/rotor_drag_fit.py`). On the
  recorded flight r4688, replayed, the estimate's error through the 90 s with no fix is 5.9 to 7.5 m at the most
  with the reading left out (the flight and three replays) and 3.0 to 7.4 m with it, 4.35 at the median of thirteen
  replays (`tools/unaided_error.py`): it helps more often than not, and a replay at this speed does not repeat.
- **A vehicle that speeds up settles on its reference speed** (specification K100): the controller's
  route-directed seed followed the route's velocity with a gain of one step. It ran at the acceleration limit until
  it had the speed it was given, the jerk limit took `a^2 / 2j` more (0.69 m/s at 5 m/s² and 18 m/s³) to bring
  that acceleration to nought, and the vehicle, whose acceleration answers a control a tenth of a second later,
  flew on meanwhile: the speed cycled about its reference, passing it by 0.3 m/s at the median of a lidar flight's
  arrivals and 1.1 at most. One vehicle sprinted three metres to a turn 1.5 m short of a wall at 3.76 m/s by the
  truth under a reference of 2.19 and met the wall's base (r4581). While the seed is given no less speed than it
  has, its horizontal control is now held to what can still be taken away over the velocity error that is left,
  `a^2 / 2j + a T <= e`, with twice the stopping laws' reaction latency in `T`; braking is unchanged. In the unit
  test of the loop a vehicle that answers 0.10 s late peaks at 2.22 m/s for 2.2 given (2.71 with the jerk's part
  alone, which was flown first and did not change the flights). `tools/reference_overspeed.py` measures the
  arrivals and the ticks a flight spent over its reference.
- **A vehicle that waits holds one place** (specification K99): while it had nothing to fly, the stack sent holds at
  the place the vehicle stood and planned horizons of no motion that began at its measured position, each anew,
  so a bias of the autopilot's velocity estimate carried the vehicle and every command followed it: one vehicle
  rose 0.33 m in 8 s while it waited for a walking body and met a ceiling (r4557). The offboard now sends a run
  of commands of rest to the first place of the run.
- **The full set on 6bb3646b** (57 flights on both sensor sets in every world, roadmap item 43's closing check; the
  table is `log/tools/efs/stage4/series.md`, the base `log/tools/efs/base.md`): no contact in the 57. Urban 1.331 m/s
  on the stereo set and 2.170 on the lidar, no failed check; the eighteen meetings without a contact with a body and
  with a positive stopping margin (+0.17 to +2.73 m by the measure as repaired above; the three side meetings of the
  stereo set, which the look above was written for, +0.76 to +2.73 m; the thinnest an oncoming body passed 0.92 m over
  its head, r4795, first read −0.01 m); the open sky 10.152 m/s; the cave four goals of five on the lidar (five in the
  base; one acknowledged 2.01 m off against the radius of 2.0) and two of five on the stereo set (one in the base);
  the finals world four of five on the lidar (two in the base) and one of five on the stereo set (the base's one). The
  flight with the satellite signal lost acknowledged its first goal 22.42 m off against 6.03 m allowed and was lost at
  its second, landing by dead reckoning 17.7 m from it where the world has no ground (r4827; 11 to 16 m in the three
  flights before it since the estimator read the rotors' drag at speed, K101): repaired by the bound above (K102), and
  the open sky's groups and Urban flown again on 91c51d0b. One goal of nine of the three flights with the signal lost
  then stood 0.06 m over its bound (r4848): its cause is the first entry above (K103), and every group that executes
  the camera estimator was flown again on 0d832bd4 (40 flights, no contact; the table's first rows). What stays is in
  the register: the unaided estimate's lead from the brake at the loss of the signal; the pass over a walking body's
  head, the thinnest of the meetings; the lidar's estimate turns a third of a degree over the cave; and seven flights
  of the tunnels in the rows that stand did not reach their goal in 900 s. The set was flown twice before, on e45bb433 (2026-12-03) and on 931bb194 (2026-12-04,
  one side meeting at −0.38 m, the look's reason), no contact in either
  (`log/tools/efs/stage4/eighth/series_e45bb433.md`, `log/tools/efs/stage4/tenth/series_931bb194.md`), and begun
  twelve times in all: the sets flown on the way met eight contacts in valid flights, each repaired (K98's brake in a
  descent, its height and its hold's places, K96's detours, K99's place of rest, K100's speed) but one, which did not
  come back: a flight with the signal lost that met an object of the park (r4536, the same row of the register).
- **A vehicle the offboard has braked stays where it stopped** (specification K98): the offboard's own brake, for a
  horizon revoked or not renewed, asked the autopilot for a zero velocity over a pinned position beside its braking
  acceleration. The autopilot's velocity loop asked ten metres a second squared for it (9.7 at the median of a day's
  brakes), the airframe gave five or six, and PX4's anti-windup left the difference in the velocity integrator,
  along the motion: a position hold after the stop can then carry the vehicle onward, toward whatever it had braked
  for. One flight of an acceptance stood 0.55 m short of a wall and went 0.22 m further into it so, a rotor's touch
  (r4399). The brake now asks for its acceleration and the velocity that goes with it (6.6 m/s² at the median),
  stops the vehicle as fast as before, and what it leaves in the integrator points back along the way flown. From
  its first rest the hold then goes back to the place it began, at 1.25 m/s at most: the brake ends a stopping
  distance nearer whatever the motion was revoked for (0.4 to 1.5 m in the city, 20 m after a brake from 11.5 m/s
  over the open sky). The vertical axis is braked the same way and no height is held while the vehicle brakes: a
  height pinned against a descent had the autopilot spend its thrust there (it hovers at 0.78 of its limit), the
  horizontal braking got 3.2 m/s² of its 5, and a vehicle stopped 0.2 m short of a platform went on into it
  (r4498, r4487). The setpoint carries the vehicle's own height beside its own vertical velocity: with a velocity
  asked and no height PX4 reads it against the derivative of its altitude, the difference of the two estimates
  became a command the brake fed back, and a vehicle revoked at 13.9 m/s over the open sky with no satellite fix
  fell 32 m to the ground under its own brake (r4689). The hold's own places (where it began and where it
  stands) go with a reset of the autopilot's estimate: left in a frame that had jumped 5.6 m in height, a hold at
  rest sent the vehicle into the ground (r4730, a flight the loaded host had voided). Versions on the way were wrong and are named in the specification's change log: the place the
  hold began named at once from the rest (the hold and the brake took the vehicle in turns for four and a half
  seconds, r4436), the hold left where the vehicle rested, and the height held through the brake.
  `tools/brake_windup.py` reads the brakes from PX4's own logs.
- **The self filter's 0.9 m is the body's model, measured and kept** (roadmap item 43 point 4, specification K97;
  the question is naipi11's, `naipi11/PX4-ROS2-NAV c45777e1`): the obstacle memory drops every return inside a
  cylinder of 0.9 m about the body's axis, 0.5 m up and down, on both sensor sets, while the lidar's own returns end
  0.394 m from the axis and the camera set has none (`tools/self_returns.py`). Lowered to the measured size, the
  cylinder was flown twice and taken back: it is the envelope every path and stop is swept with, and evidence
  inside it leaves the planner no start and the execution no stop. The numbers are stated in the configuration and
  held to the envelope by a test; no behaviour changes.
- **A passage the planner's detour budget did not reach is no longer closed** (roadmap item 43 point 3,
  specification K96; found by naipi11, `Based-on: naipi11/PX4-ROS2-NAV a690f87d`): a lattice edge whose straight
  segment the body does not clear is tried through a short step off it, within a budget of 256 probes an update, and
  an edge the budget did not reach was cached blocked like one whose every detour was refused, until an obstacle
  left the map. In an Urban flight the budget ended in 594 updates of 611 and 372749 edges were left so. The budget
  is no longer spent in whole fans on edges into a node or through waypoints the body cannot occupy, and an edge it still does
  not reach is owed its detours: it gets them when a search asks it again or from what an update leaves of its
  budget (of its time, when the vehicle is shut in), and an edge opened so reaches both searches. On the same
  flight 7940 edges that had stayed blocked are opened by a later budget; the planner's update takes what it took.
  Detours are tried only while the planner holds no route to the goal: given to every blocked edge at all times,
  they took the lidar set's routes off the lattice's levels, and two flights of ten in the finals world followed a
  route half a metre down at a ramp and met it with a leg (r4491, r4496). `PERSISTENT_PLANNER3D` counts
  `edge_refinement_probes`, `edges_left_to_refinement_budget`, `refinements_left_to_budget` and `edges_refined_late`.
- **The stereo estimate says how far it may have drifted** (specification K95, R2): its published position sigma
  carries half a percent of the path flown with no absolute position (its filter's own sigma was 0.44 m after
  1.6 km, with the estimate 3 to 11 m off), and a flight over the open sky with no satellite signal at all has its
  goals judged within two sigma plus the capture radius, as a flight whose signal is lost by a fault already was.
- **CI runs green on GitHub**: the arm64 job's container gets a home its user may write, and two script tests that
  need a 16-CPU host skip on the runners' four.
- **A citation file and a configured DeepWiki** (roadmap item 62): `CITATION.cff`, `.devin/wiki.json` with the
  invariants and the figures the generated wiki left out, the invariants in the README.
- **The stereo depth no longer lays a surface behind a near one** (specification K94): each of its two searches
  answers for its own depths. The far search's answer stood wherever the near one was silent, and a wall 0.6 m beside
  the vehicle, or the floor under the resting cameras, was returned a metre behind itself; the near search read walls
  4 to 5 m away a pixel short. On the frames and poses of two surveys the maps' displaced sheets fall from 14 to 4
  and from 5 to 2; three surveys flown on the rule hold 7, 8 and 12 against 19 and 13 before the loop closures.
- **The registration's heading stays within what the magnetometer holds** (specification K57): the stereo estimate's
  registration against its own map no longer turns the frame by more than 0.7 degrees where the magnetometer's prior
  is on; unbounded it walked to 2.5 degrees on surveys and laid walls twice.
- **A survey's stack bag is its flight** (specification K62): a recorded flight bridges the simulation's clock
  before the recorder and the stack, the simulated image source holds its frames until the recorder listens to
  them, and the camera's gain is recorded with the frames. A 17-minute survey replays to 0.000 m at the 95th
  percentile (0.008 m at most); before, a survey's replay stood 0.09 to 0.35 m from its flight.
- **The replay gate compares the replay it has just run**: `tools/replay_stack.sh` removes an earlier replay's
  record first. The recorder refused the existing directory, and from 2026-11-06 `./tools/gates.sh --replay`
  set the kept flights against their first replays; replayed anew the kept bags stand (0.016 and 0.000 m).
- **A guide in English and a map of the architecture** (roadmap item 49; the idea is hundong2's, whose Korean course
  and architecture map showed the need, `docs/forks.md`): six steps under `docs/guide/`, from what the project is to
  extending it, and `docs/guide/architecture_map.md`, whose every component links to its files and to the
  specification's row. Every command was run while the guide was written; a script test holds its links.
- **The stereo estimate closes loops** (roadmap item 41, stages 1 to 4; specification K92): a keyframe a metre keeps
  ORB features with the pair's depth, a place seen again within the estimate's measured drift is recognised, gated by
  its geometry (a repeated flat surface answers a period away and is refused), and a pose graph of our own moves the
  estimate's frame by it; `LOOP_CLOSURE=act|measure|off`. On three Urban surveys the estimate came back 0.03 to
  0.38 m from the truth (0.21 and 1.11 m without), no closure of 188 accepted wrongly. Over the open sky without the
  satellite signal no place is seen again and nothing is closed. Beside ours on EuRoC: ORB-SLAM3 and Kimera-VIO
  (`tools/vio/closure_references.sh`).
- **Whether the lidar set needs a loop closure, measured** (specification K93): it does in the held-out worlds (walls
  laid twice in every finals and cave survey map, the estimate up to 5.9 m off) and not on Urban; not implemented.
  Tools: `tools/ideal_closure.py`, `tools/lio/false_recognition.cpp`, `tools/lio/extract_stack_bag.py`,
  `tools/loop_closures.py`.
- **The survey calls a vehicle back into its box** (specification K59): a vehicle whose way to a vantage led out of the
  flood's box (the volume and 40 m) had no reading, no end and the last goal to fly to; with no cluster chosen it is
  now called back to the last vantage it reached, once until a reading places it again (`SURVEY_RECALL`). Found on
  the cave's lidar surveys r4255 and r4256, which flew 1.0 and 1.4 km of tunnels away from their volume and never
  ended. The first version of the call, to the last pose inside the box, parked r4261 on the box's face within a
  wall's clearance, where it touched the wall.
- **A flight whose simulated autopilot lost its IMU stream is void** (specification A15): the mission check prints
  `VOID: autopilot lost its IMU stream in flight` on the autopilot's own `Accel #N fail: TIMEOUT`, and the flight is
  flown again (r4256: a hole of 140 ms, the autopilot's height left the truth and the vehicle sank onto the floor
  out of a hover).
- **Continuous integration, checked locally** (roadmap item 46): `.github/workflows/ci.yml` builds the dev image and runs
  the gate's checks on x86-64 (the format of the whole tree, the build, the unit tests but the two that need a CUDA
  device, the script tests, clang-tidy and cppcheck on what a push or a pull request changes) and the onboard build with
  its unit tests on arm64; read-only, every action pinned by its commit. Not run on GitHub yet. On the way:
  `scripts/check_cpp_quality.sh` fails where git cannot read the repository instead of checking nothing, and takes
  `QUALITY_BASE`; `make test` takes `CTEST_EXCLUDE`; `tools/onboard_image.sh` builds `px4_ros2_cpp` apart
  from the package's options (a CMake warning); the lidar estimator test's ctest timeout is 600 s, for emulation.
- **A failsafe ladder** (roadmap item 44, specification K90): hover, the landing where the vehicle stands, the landing
  without an estimate, motors off, each rung entered and left by what is measured. A position source heard once and
  silent for half a second is dead reckoning: the lidar's hung estimator had been answered by nothing and a rotor met
  the staging area's base at 3.3 m/s (r4196). A planner lost for five seconds is answered by the mission's own landing,
  given up if the planner returns, in place of the autopilot's land mode, which left the vehicle armed on the ground.
  Flown a rung a flight on each set (r4204 to r4209), no contact. The evaluation pilot's schedule hangs an onboard
  process and lets it go on (`PILOT_EVENTS` `fault:stop:NODE@T`, `fault:resume:NODE@T`).
- **The stack as a mode of PX4's own, a flag** (roadmap item 44, specification K91; `px4_external_mode`,
  `PX4_EXTERNAL_MODE=true`): registered through px4-ros2-interface-lib (Auterion, BSD-3-Clause, `b6d52ad1`,
  `scripts/setup_px4_ros2_interface_lib.sh`, built beside the package), selected and left by the pilot, known to the
  autopilot's arming checks and failsafe; the stack still commands no mode. The evaluation pilot flies it through
  PX4's Takeoff. The Urban five and five through it: no contact, the lidar accepted, the stereo set with two goals
  off by the estimate's drift; the default stays offboard.
- **A refused commit says why its latest-evidence revalidation refused** (roadmap item 43 point 5; the clauses,
  the function and the test are naipi11's, `b7b2a6d2` in the form of `d7ed1713`). `evidence_not_current` could not
  tell a published path that met new evidence, a stop the world asked for, from a sweep that could not be made,
  a tick the next one may publish. The revalidation now answers with its clause
  (`path_meets_persistent_raw_evidence`, `path_meets_latest_sensor_evidence`, `path_refused_mechanically`,
  `view_incomplete`, `raw_world_unavailable`, `path_points_empty`, `braking_fallback_absent`,
  `hold_position_meets_raw_evidence`) and the view it was read on (`command`, `braking_fallback`, `stop`,
  `hold`); the commit's line prints both for every such refusal, the refused stop's line carries them, and
  `tools/refused_stops.py` counts them. A stop refused in its preparation prints the identities of everything it
  was prepared from (their `b8592414`). New tool `tools/airframe_braking.py` (theirs, `d59ba2ac`);
  `tools/crash_context.py` prints what was commanded against what was flown before a contact (the idea of their
  `crash_window.py`, read from this repository's own records).
- **A flight whose autopilot exited is void** (roadmap item 43 point 2, specification A15; the finding and the
  rule are naipi11's, `scripts/px4_liveness_runtime.sh` of their fork). When the launch has returned the flight
  script reads whether the autopilot's own process is still alive; a flight it had left gets `autopilot_exit`
  in its manifest and `PX4_EXITED_IN_FLIGHT` in the autopilot's log, the mission check prints
  `VOID: autopilot exited in flight` in place of its checks, and `tools/host_verdict.py` and
  `tools/fly_until_valid.sh` void the flight and fly it again.
- **A law for a slow computer: a planned horizon carries a renewal promise** (roadmap item 44, specification
  K89). The braking contract charged 0.10 s of reaction and nothing kept the planner to it: a horizon the
  planner did not renew was flown to the end of its lease of 4 s, into whatever was seen after it (r4150, a
  rotor's touch in the cave; r4176; r4182). The promise is how long after a planned horizon the planner
  publishes the next, measured over its own last intervals (1.5 times the longest of 25, 0.2 s at least).
  The speed laws charge what it takes over its floor as reaction latency, and admit no speed past 1.0 s; the
  offboard brakes a planned horizon it has held longer than its promise without another
  (`HORIZON_RENEWAL overdue=true`) and flies on with the next. Nothing remembers a slow tick.
  `MppiTrajectoryHorizon` carries `renewal_promise_ns`; the planner's track carries `renewal_promise_s`.
  Four load flights without contact (three at twice real time, 1.918 to 2.017 m/s, one at 1.5); an ordinary
  flight is charged on 2 to 4 percent of its ticks on Urban and 26 percent under the open sky. New tool:
  `tools/renewal_promise.py`.
- **The offboard holds where the vehicle stands when a horizon lapsed unflown** (r4181). A horizon received
  on the pad and outlived by the takeoff was held at its last point, a metre under the vehicle: a step of
  position and of heading the autopilot flew down onto the pad. The end of a horizon is held only if the
  horizon was flown.
- **The autopilot's status is admitted against its receipt on the node clock** (specification K24). At twice
  real time the autopilot's clock ran ahead of the monotonic receipts by the whole of the admission's lead,
  the status went in and out of probation and the planner refused its ticks for seconds (r4181, r4182); a
  load flight at 2.0 now measures the load.
- **One flight profile: the open sky read from what the sensors measure** (roadmap item 45, specification V3,
  K75, K76, K85, K88; the owner's requirement of 2026-11-17 that nobody switches a mode of the environment).
  The world's file named a `flight_profile` and the launch gave the open sky its own figures. No world states
  a kind of space now and the caves and the open sky are flown by one launch. One for every world: the
  ceiling of 15 m/s, the acceleration 5 m/s², the vertical 3 and the jerk 18, in the configuration alone (no
  Makefile target names a number of the flight; `CRUISE_SPEED_MPS`, `ABSOLUTE_SPEED_LIMIT_MPS` and
  `MAXIMUM_HORIZONTAL_ACCELERATION_MPS2` override as before), the takeoff's hover, the memory's rate of
  publication, its box by the world's own ceiling. The sensor set's: the lidar's scan age, window margin,
  cone of clear sight and the margin of the leg over the seen; the stereo set's planner keeps the profile it
  has flown (6.5, 10, 4, 1.4, 12), under the airframe's ceiling it flew a longer way to the same goal. Chosen
  in flight: every scan of the lidar reads whether the sky is open over the vehicle, and by it the memory
  places and traces the scan's returns and the planner takes the lidar's promise of detection tick by tick
  (35 m for obstacles of 0.75 m under an open sky, 14 m and the voxel under a roof); the leg over everything
  seen is first taken only where the memory has seen the way up free. `LatestSensorObstacleScan` carries
  `sky_open`. The pair's shadow memory beside a navigating lidar, which nothing consumed, is removed.
  Accepted by the open sky's R8 (10.328 m/s at the mean of five) and the Urban five and five (1.384 and 2.411
  m/s), no contact. New tools: `tools/sky_above.py`, `tools/true_path.py`.

- **The vehicle turns its look to a body it has not read** (roadmap item 21; specification K87): while the
  memory holds a body its last scan did not show, within the 10 m a place is kept in, the heading turns to where
  it stood, so that the next scans look there and either read the body or take it off. At rest the heading goes
  straight to the place; in flight it leaves the motion only as far as puts the place 15 degrees off the
  heading, and only while the motion stays 10 degrees inside the forward sensor's field, so the speed law is not
  touched. A stationary hold turns too: it names the place's bearing and the offboard closes the heading to it
  by the yaw rate (a hold that names no place keeps its heading, as before). The planner's track names the rule
  `body`. No new topic or field: the bodies' message already says how long each has gone unseen. Accepted on
  35436008: eighteen meetings with a walking body (r4077 to r4094) without a contact, the stopping margin
  positive in every one (+0.08 to +2.84 m; one of eighteen was -0.47 m in v0.8.0), and the Urban five and five
  at 1.350 m/s on the stereo set and 2.334 on the lidar.

- **A body is taken off by a look at where it stood wherever the vehicle has a look to take** (roadmap item 21;
  specification K66): the stand's time of a body no scan shows ran by the clock unless one of two cases held
  (beside the vehicle, behind a surface), and a body that walked aside of the thermal core's frame beyond the
  pair's reach was no body 5 s later (r4017, the stopping margin -0.47 m; 33 such bodies over the 24 meetings
  kept from v0.8.0's code, by `tools/unlooked_bodies.py`). One measure now says whether a look is outstanding
  (`ObstacleMemory3D::lookOutstanding`): the two cases, and a third, the place aside of the core's frame where a
  turn of the heading would bring the body's upper half into it. The time stands still while one is; it runs
  where the scan looked and where no turn would show the place. The frame rides with every scan, its angles and
  range the memory node's `body_view_*`.

- **One flight chain a checkout** (roadmap item 43 point 7; the finding and the rule are naipi11's, PX4-ROS2-NAV
  `54635cd6` and `cc30b16a`): nothing refused a second flight of one checkout, and every tool that flies cleans
  the checkout's simulation before and after its flight, so a second series stopped the first one's flight and
  wrote a run's record under its number. Whatever flies now takes a lock first
  (`scripts/flight_lock_runtime.sh`): the sim wrappers and the series tools on the host, and the flight script
  in the container for a flight started by `make` alone (on the host `scripts/container_run.sh` takes it for a
  `make sim-*` before the container exists); whoever comes while it is held is refused with exit
  status 3, the holder named, before it cleans or starts anything. The lock is `flock` on a file under `log/`
  that the host and the containers share, so the kernel releases it when its holders die and no pid is compared
  between containers (theirs is a directory with its owner's pid, read through `/proc`; here every flight has a
  container and a pid namespace of its own).

- **The cleanup stops this checkout's flight alone** (roadmap item 43 point 6; the finding and the way are
  naipi11's, PX4-ROS2-NAV `20121042` and `bb3e6d20`): `scripts/cleanup_sim_processes.sh`, which every series
  runs between its flights, took any container of the dev image for its own and, on the host, any process
  whose command line matched a simulator's, so one checkout's cleanup stopped another checkout's flight. A
  container is now this checkout's by the mount of its root alone, and the process half reads only the pid
  namespace it runs in: a container is stopped as a container. Proven with two decoy containers (two
  containers and four processes selected before, one container and no process after).

## v0.8.0 (2026-11-20)

The vehicle outdoors and among people. On the open sky the full sensor set
(the 3D lidar for the obstacles, the camera set for the estimate, the
satellite fix fused whole while it is trusted) flies a 1.6 km route through
three goals at 10.27 m/s mean (specification R8; the open sky's own speed
profile, read from the airframe's measured envelope). Warm bodies that walk
are read by the thermal core on both sensor sets, kept in a moving layer of
the obstacle memory, followed between scans and owed a stopping law of their
own (roadmap item 21, stages 1a to 2; K64 to K66). The survey is a mission:
with no goal the vehicle flies to the frontiers of its own memory, comes home
and lands, and the memory it brings back is persisted and checked as a static
map that the next flight starts from (items 34 and 11). The stack was flown,
with nothing adapted, in two worlds it had never seen, the cave circuit and
the finals world (item 33).

Beside it: a stop the commit refused only because its tick's input had aged is
prepared once more and published, so a moving vehicle with a certified stop
in hand is no longer left to the offboard's local hold (item 43 point 1, K86;
the clause names of the refusal are naipi11's); the lidar-inertial estimator
learns its accelerometer's bias and takes the rotors' drag as the velocity of
an axis its scans do not observe (K70); the magnetometer's heading holds the
stereo estimate's yaw (K60); the whole stack is recorded and replayed
(`RECORD_STACK_BAG`), and a flight's record opens in a viewer without the
stack (item 42); a simulation faster than real time as a stress flight (item
38); the recordings are rendered on a virtual display, off the desktop. After
a fix the flights are what the change acts on and the Urban five and five
(specification A14, `tools/fix_series.sh`); the mean speeds measured before
this release are the norm (the owner's decision of 2026-11-17).

Validated on Urban Circuit Practice 01 (`environment-assets-urban-v1`) on the
flight code of 2a2541c7, without GNSS, no static map, the clear location, the
imperfections profile on, the repository's defaults: the 3D lidar five of
five, complete and collision-free, 2.347, 2.421, 2.307, 2.212 and 2.262 m/s
(mean 2.310, above the target 2.28) with the true position 0.20 to 0.45 m
from the goal (r4037 to r4041); the stereo set five of five collision-free
and complete (r4032 to r4036), 1.290, 1.426, 1.415, 1.351 and 1.489 m/s (mean
1.394, above the target 1.16), the true position at the goal 1.54, 1.48,
0.58, 2.02 and 0.84 m: one of five beyond the 2 m, by two centimetres (r4035;
the stereo estimate's drift, the register's row), not a contact. No attempt
was voided. The eighteen meetings with a walking body on the same code (r4010
to r4031): no contact, no trace of the body older than the layer's life, the
stopping margin positive in seventeen (+0.25 to +4.19 m) and -0.47 m in one,
the camera set's meeting with a body from the side (r4017, passed 0.67 m
off). The other locations were flown once before the release, on the flight
code of c812a502 (fifty-seven flights with the Urban ones, r3931 to r3991,
none with a contact; only the warm bodies' code changed after them): the open
sky's five 10.169 to 10.352 m/s; the cave world on the lidar five of five at
its goal; the finals world on the lidar two of five, on the stereo set one of
five. The series is in `log/tools/release_v080/series.txt`. The package
version is 0.8.0. No recording and no post go with this release.

Known limits, each a row of `docs/technical_debt.md`: a body that comes from
outside the camera set's fields at the vehicle's own level is not answered in
time (r3944, r4017: stopping margins of -0.33 and -0.47 m, no contact); the
cave world on the stereo set reaches its goal in one flight of five within
the 900 s (wandering through unknown branches; the code of 2026-11-08, whose
series acknowledged it in five, does the same flown again today); the finals world's two levels are reached in two flights of
five on the lidar; without the satellite signal at the open sky's speed the
first goal is acknowledged beyond its published uncertainty (5.46 m against
5.44 m, and 27 m in one flight); the lidar set's place along an axis its
scans do not observe drifts at 0.2 to 0.6 m/s, and it has no landing of its
own when its estimate is withdrawn (two flights of the finals world met a
tunnel so before K70's repair); the camera set alone flies the open sky at
1.66 m/s, the pair's braking contract.

The goals of 2026-11-02, 2026-11-05 and 2026-11-17, on main from v0.7.0 to
this tag:

- A stop refused at its commit says why (roadmap item 43, point 1): its line carries the commit's stage, the clause
  that left the previous control's evidence not current, the input's and the feedback's ages against their limits,
  whether the objective and the navigation were still current, and a running count, as do the revocation of a moving
  vehicle and the refused commit. The clause names and the idea of naming them are naipi11's (PX4-ROS2-NAV,
  c2fed51a).
- A stop the commit refused only because its tick's input, control evidence or objective had aged is prepared once
  more and published (roadmap item 43 point 1, specification K86): a moving vehicle with a certified stop in hand is
  no longer left to the offboard's local hold for it (2673 times in the counted flights kept on 2026-11-17, none in
  the flights since). The goal is given up for the start only when the start is reachable on the same memory (F15).
  `tools/refused_stops.py` reads what followed every refused stop of a flight.
- A warm body the memory has read stays read while a surface hides where it stood (specification K66): within
  10 m of the vehicle the stand's 5 s no longer take off a body that walked behind a wall, so the vehicle does not
  come down to a body's level into a passage the body went up (a side meeting of the acceptance had a stopping margin
  of -0.33 m so). The planner's law keeps 0.9 m between the vehicle and a walking body's envelope (0.6 m before): what
  the encounters' measure charges a vehicle that stands, so that a pass at the planner's level over a head is waited
  out and not flown at (an oncoming meeting passed 0.81 m over a head at 0.75 m/s, the margin -0.08 m).
- The measured speeds are the norm before the release (the owner's decision of 2026-11-17; specification R3, R8,
  K55): the mission check reads the cave world and the finals world on the lidar, the open sky on the camera set
  alone and the open sky with the satellite signal lost against the means their series flew; what separates the
  speeds from where they could be is one row of the technical debt. `tools/cave_way.py` reads a cave flight's way
  and `tools/lio/degenerate_lines.py` what a lidar flight's estimator said of its unobserved axis.
- The lidar-inertial estimator on an axis its scans do not observe (specification K70): it learns its accelerometer's
  bias from the velocity the scans take back along the axes they observe, and it fuses the rotors' drag as the
  unobserved axis's velocity, so a straight tunnel no longer leaves that axis to an integration nothing corrects. An
  axis is unobserved under 0.005 of information per matched point (0.01 before: a sloped tunnel the barometer holds
  fell under it). On a finals flight's record ten seconds on the IMU alone end 0.62 m off at the median, 2.32 m
  before, and forty seconds leave the velocity 0.21 m/s off with the drag, 0.46 without
  (`tools/lio/dead_reckoning.py`, `tools/lio/drag_dead_reckoning.py`). Two flights had lost their estimate in a
  tunnel and met it in the autopilot's blind landing.
- The survey is described as the project's first mission: `docs/missions.md` gives its order (a volume), its flight,
  its result (the map), when it is done and what it does not do yet. `tools/world_series.sh` flies the series of the
  worlds one at a time, and `tools/flight_sweep.py` reads every flight of a series for what is wrong with it.
- The recordings off the desktop: `tools/virtual_display.sh` runs a command with its windows on a virtual X display
  (Xvfb), and with VirtualGL unpacked (`--install`) the recording windows draw on the GPU there, so a flight's
  pictures are rendered while somebody works at the machine. The recordings show the vehicle's speed (now and the
  mean) and the walking bodies of roadmap item 21.
- The clearance laws read a contact within 0.02 m (specification K18): the laws of the motion under execution and of
  the route compared the body's clearance to the millimetre and held the vehicle at references of 0.04 to 0.14 m/s,
  which the airframe does not fly, until the position's noise freed it; a body within 0.02 m of evidence is now in
  contact and a contact ahead is reached at 0.27 m/s. The lidar set flies the location at 2.16 to 2.41 m/s over ten
  flights with no route released as stalled (1.76 to 2.54 before, none to eight releases a flight).
- The open sky at 10 m/s (roadmap item 39 stage 5, specification R8, V3, K75 to K85, A7): on the full set, the 3D
  lidar for the obstacles and the camera set for the estimate with the satellite fix fused whole while it is
  trusted, the 1.6 km route through three goals is flown at 10.22 m/s mean over five counted flights (10.04 to
  10.44), without a contact. The open sky's speed profile is read from the airframe's measured envelope
  (`tools/airframe_envelope.sh`); the planner offers the leg over everything the memory holds without a search;
  the latest scan's cone of clear sight counts as observed range; a descent is brought to nought at its route's
  lowest height; a goal another leg follows captures a vehicle that passed it where it rests; the memory's line
  is handed over after a reset of the autopilot's frame; the host's verdict voids a flight whose estimator sent
  the autopilot a pose older than 300 ms.
- A flight's record in a viewer without the stack (roadmap item 42, specification K73): `tools/view_flight.sh <run>` opens
  the stack bag in Lichtblick with a layout a sensor set (`tools/viewer/`) and the run's other records beside it
  (`tools/flight_records_mcap.py`: the true pose, the obstacle memory, the speed laws, the budgets); nothing is built or
  sourced.
- Maps from the survey (roadmap item 11, specification K67, K59, K68, R9): the survey reads its frontiers in the flood's
  box and keeps those that lead into the volume, a cluster and the survey's end are confirmed by three readings; the
  stopping laws brake along the motion (the vertical figures for a descent); `tools/survey_map.py` persists a survey's
  memory as a static map artifact and `tools/survey_map_check.py` validates it against the truth (coverage, alignment,
  displaced surfaces, raw collision); the cave world's survey scenario, the urban survey's larger volumes and the
  flight inside the surveyed volume. A survey's map is the obstacle memory's first content
  (`MEMORY_PRIOR_OCCUPANCY_3D_PATH`, K71) and is flown by on both sets. The stereo set's survey covers its volume whole
  and ends: a frontier cluster wider than the sensor's reach is read in parts and a pocket of unknown smaller than the
  body is no frontier (K59), and the stereo memory's free rays end at a surface the memory holds (K72). The finals
  survey flies without a contact: the stopping laws read the column the vertical motion sweeps (K69), and the
  lidar-inertial estimate is unhealthy after ten seconds on a degenerate axis (K70). `tools/memory_layers.py`,
  `tools/survey_frontier_parts.py` and `tools/replay_memory.sh` read a memory after the flight.
- Roadmap item 41 stage 0 measured: what the estimates come home with on routes that return, with and without the
  stereo estimate's registration and magnetometer prior (`tools/replay_variant.sh`, `estimate_error.py`'s end figure).
- The held-out worlds flown inside their shells (roadmap item 33, specification K55): twenty flights on one commit
  without a contact; the cave world reached on both sets, the finals world's two levels reached by the lidar set in two
  flights of five and by the stereo set in none (the planner's optimism in unknown space, I1, in the register); three
  register rows of the old flights withdrawn, `tools/body_truth_clearance.py` reads a world's own truth grid.
- Warm bodies that walk (roadmap item 21 stages 1a, 1 and 2; specification K64, K65, K66, F23): a walking body
  in the simulation (`scripts/moving_bodies.py`, the scenarios `sim-urban-walking-body`, `-oncoming`, `-side`), the
  thermal core's reading of bodies on both sets, the obstacle memory's moving layer (what moves is told by how it
  behaves; no decay by age), the bodies followed between scans with their sweep along the measured velocity and a
  person's reach, and the planner's stopping law toward a closing body. Since 2026-11-13: a body is read by the
  core's marks with a cluster or without one and is unseen until a scan has looked at where it stood; the place kept
  for it is a walk wide while its walk is not measured and 0.75 m over its head; a cluster seen to step without the
  class is swept and hands the planner no body; the law is owed to the worst place a body may stand in, and a climb
  and a route that leads away owe it nothing. Since 2026-11-16: a body the pair does not return is laid by its
  apparent size from the core's sighting, the place of a body within 10 m reaches the vehicle's way out (the vehicle
  has risen to the level over the body before it comes), one group of the core's marks is one body, and a column
  that stands taller than a body is a surface, never the moving layer's (the wall a warm body stands by stays a
  wall on the camera set too). Accepted on 81a31584: the stopping margin positive in all eighteen meetings of one
  series (three scenarios, both sets), five flights a set past the crossing body without a contact (1.267 and
  2.019 m/s against 1.433 and 2.321 without the body). Tools: `thermal_body_rig.py`, `wall_by_body.py`,
  `body_contact_rig.py`, `body_encounters.py`, `thermal_frame_bodies`.
- The camera set's stack replay meets its contract with the autopilot's IMU at every sample, and a camera
  bag is kept in the replay gate beside the lidar's (roadmap item 36, specification K62): a recorded flight
  replays to 0.000 m over every pose, twice the same (r2944, r2945). Five repairs: the barometer's pressure
  as a windowed mean, the update's choice among closed tracks independent of the map's order, a depth frame
  registered against the long-lived map on the frames' grid, the replay's player holding its publishers
  before the first message, the filter's first step from the declared pose started at the sample of the
  declared stamp. The frame record names the IMU samples of each frame; the gate compiles what differs
  from HEAD itself; `tools/replay_first_poses.py`, `tools/bag_imu_losses.py`.
- The planner's navigation input bounds the yaw rate it may measure by the autopilot's limit, not by the
  cap on what the gaze commands: on the lidar set, capped at 0.8 rad/s, every overshoot of a turn was read
  as no navigation and the planner ticked nothing through it, 14 to 18 s of a flight; r2959 met a wall so.
- Stopping a simulation removes the Fast DDS shared-memory segments its processes left on the host
  (`scripts/fastdds_shm_cleanup.py`).
- The whole stack recorded and replayed (roadmap item 27 block 6): `RECORD_STACK_BAG=true` records the stack's
  inputs and outputs beside the flight, `tools/replay_stack.sh` runs the stack again on the bag without the
  simulator and the autopilot and `tools/replay_compare.py` sets its outputs against the flight's. The sensor
  set's mounts in one place, `drone_city_nav/config/sensor_extrinsics.yaml` (block 3). The pair's frames
  through shared memory in the container (`docker/fastdds_profiles.xml`). The step controller announces a
  step only after the step's sensor outputs are out (roadmap item 36). Under the step controller every sensor's
  noise but the IMU's is removed from the runtime models, so a seed repeats the IMU's noise (gz-sensors' one
  generator across gz-sim's parallel sensor threads); `tools/imu_twins.py` compares two twins' autopilot samples.
  Under the step acknowledgement the planner reads every stamped input a step after its stamp and its tick
  waits for its world and route lanes (roadmap item 36). The autopilot's IMU reaches the stack at every sample
  (`scripts/setup_px4_autopilot.sh` gives `/fmu/out/sensor_combined` a rate limit of 1000 Hz in the client's
  `dds_topics.yaml`; without one the client sent one sample in 2.5, its choice the order of its threads, and two
  flights with the same seeds levelled on different rests); the lidar-inertial rest is 125 samples, half a second.
  The stack's determinism is the replay's contract (the owner's decision of 2026-11-05): one bag a sensor set kept
  under `log/tools/replay/regression/`, `./tools/gates.sh --replay` replays both (`tools/replay_stack.sh` takes a
  kept directory, chooses the set's rate and exits with the verdict).
- The ordinary flight carries a steady light (the owner's decision of 2026-11-05): `LIGHT_FAULTS` is `none`
  unless a scenario names a failure; the moderate flicker stays in the long flight under failures and on request.
  The recording's overlay names the satellite fault being injected beside the vehicle's own verdict.
- The held-out scenarios start inside their worlds: `tools/heldout_scenario.py` keeps to the space the world's
  shells enclose (until 2026-11-05 it took the void round the tunnels, and the finals and cave flights flew outside
  the worlds); both scenarios and the finals survey are drawn again, roadmap item 33 is reopened. A scenario's start
  and goals are proven inside the world by four independent tests (`tools/scenario_inside.py`: rays, the world's
  tiles, the shells, floor and ceiling), the proof written into the scenario and measured again by the flight's check.
- The estimators read their inputs the same in a flight and in its replay (a frame or a scan waits for
  the streams past its stamp, the rest and the pose's declaration by stamps, deep queues for the
  barometer and the magnetometer): the lidar set replays within 0.012 m at p95, the stereo set to 0.000.
- The magnetometer's heading as a prior on the stereo estimate's yaw (roadmap items 39 stage 3 and 40, K60):
  the camera process relays the vehicle's magnetometer, the estimator fuses the field's direction from the reading
  nearest each frame against its direction at rest; the clean vehicle's frame turns +0.07 degrees, under the
  imperfections profile 0.15 to 0.80 with the goal met in five of five. The profile carries the magnetometer's
  noise (K52); the field's disturbance beside a vehicle's currents is a scenario of its own,
  `MAGNETIC_DISTURBANCE=ntu`. Roadmap items 35 and 40 done.
- The survey mission (roadmap item 34): with no goal, the vehicle flies to the frontiers of its own
  memory inside the volume the scenario orders, looks at each from what it has seen, and comes home by
  its own track when none is left; the mission check reads the coverage of the volume's reachable truth
  (0.763 on the Urban volume on both sensor sets, R9) and the rules are K59 under F20. Scenarios
  `sim-urban-survey-*` and, on the held-out finals world, `sim-finals-survey-*`.
- The recordings of the held-out finals world and the open sky (the owner's word of
  2026-11-02): `render_flight.sh` takes them as scenarios; the vehicle's marker,
  the followed frame and the evaluation overlay are drawn in the map frame and
  the rendered flight's world replay moves the model in the SDF frame, so a world
  whose map frame is moved from the SDF frame (finals 233 m) holds together on
  the pictures; the overlay's fourth line names the satellite signal's trust on
  the hybrid profile (K56).
- The stereo estimate's registration against its own map acts only when three
  consecutive readings agree within the step (K57): r2772's frame had walked 2.3 m
  on 36 readings that pointed every way, the goal missed by 5.1 m.
- `REAL_TIME_FACTOR` above 1 is allowed as a stress flight (roadmap item 38, K25):
  the preparation writes it, the mission check names it, the host verdict and the
  watchdog read their floors from it as before; never the acceptance's figures.
  Measured on the development host: the lidar set holds 1.5 (five of five, 2.220
  m/s on the simulation clock against 2.323 at 1.0) and breaks at 2.0 (the planner
  starved under the ESDF rebuilds, the register's row); the stereo set holds no
  factor above 1. Roadmap item 38 done.
- Roadmap item 28 (the MPPI engine beyond CUDA) closed by record, waiting for the
  board: steps 1 and 2 shipped in v0.7.0, step 3 (the Adreno 650's rollout count,
  `shaderInt64`) is item 37's point 1; the Vulkan tick's cost stays in the register.
- The source size contract reviewed with the owner (a production source at most
  1000 non-blank lines, a test 1500, a band from 90 percent in which a file only
  shrinks or is split, never squeezed to fit) and the seven sources in the band
  split by theme, every member or block moved whole: the simulation runner's
  helpers into the sourced runtimes, the mission check's estimator checks into
  `scripts/localization_evidence.py`, the launch arguments into
  `launch_arguments.py`, the stereo estimator's update laws, the planner's
  diagnostics file record, the mission monitor and the stereo depth node each
  as a header and themed sources. The acceptance flown again on that code: the
  lidar set five of five (r2754 to r2758), the dark void three of three; the
  stereo set, after the registration's consistency gate found on the way (K57),
  five of five with B 0.85 to 1.76 m at 1.20 m/s (r2775 to r2787) and the void
  three of three again.
- The stereo estimate's registration against its own map as a module
  (`src/stereo_map_registration.cpp`, roadmap items 19 and 40) with a measuring
  mode (`MAP_REGISTRATION=measure`), and the measurement of roadmap item 40: on
  a one-way route the registration reads at most a tenth of the heading's
  drift with no steady sign (six Urban flights), so nothing acts along the way;
  the item stays open with the physics and the ways that remain (K57).
- The mission monitor's rejection line of a waypoint acknowledgement names every
  predicate of the payload and of the identity's time window (r2719: a terminal
  acknowledgement rejected as "invalid" left the mission holding at its goal
  for 300 s, and the hold followed the sinking vehicle onto the roof below).
- The barometer's height since the declared pose is a prior on the stereo
  estimate's height on every frame (K58, the lidar's K45 for the stereo set):
  r2721's height drifted 1.2 m in 250 s under the imperfections profile and the
  vehicle climbed into an eave; the vertical error's p95 0.22 to 0.79 m since.
- The last waypoint's capture reports itself again on every confirmed capture
  (K30): a terminal acknowledgement the monitor rejected left r2719 holding at
  its goal for 300 s without its landing.
- The open sky (roadmap item 39, stages 0 to 2): the `open_sky_baylands` world
  and its point-to-point scenario; the `hybrid` localization profile — the
  visual-inertial estimator reading the satellite fixes, every fix one
  measurement of trust (the residuals against the estimator's prediction, the
  fix's agreement with itself, its position and clock steps; trusted after 5 s
  of agreement, ended by one disagreeing fix or by half a second without a
  fix, back after the window, no latch), the fix fused while trusted, the
  estimator's drift while unaided lent to the measurement and to the fusion;
  the simulation's fault relay (`GNSS_FAULTS`: lost, flap, jam, degraded, walk,
  jump, replay, bad_velocity, bad_time, return_offset) and the mission check
  that holds every fault to the trust's loss and return and every goal to the
  estimator's published uncertainty (F22). The gates measured (p99 x 2 over
  three honest flights), the reaction time replayed by `gnss_trust_replay`.
  Measured: hybrid at every goal within 1.5 m over 1.6 km on twelve flights;
  the estimator alone drifts 1 to 4 percent there; the ten variants and a
  flight of four faults read on the next fix; a returned offset within the
  estimator's own possible drift is the one failure the measurement cannot
  tell apart (K56, R8 measured).
- The environment pipeline drops a visual's material element that the removal
  of its OGRE script leaves empty: the simulator read the empty element as a
  material of its defaults, black, over the mesh's own materials, and the
  open-sky park's foliage rendered black (the vehicle read it as unlit
  surfaces under a working light, K12). Found by an isolated render of the
  park mesh under the stereo set's camera; the other environments carried no
  such element and look as before.
- The held-out worlds (roadmap item 33, N2 closed): the cave circuit and the
  finals world flown by the urban code with nothing adapted, twenty flights on
  one commit, every failure read to its rule. The scenarios drawn from each
  world's truth grid by `tools/heldout_scenario.py` with a recorded seed (the
  reachable free component at the body's radius plus 0.5 m under a ceiling,
  the start on a pad over a flat patch, the goal over a landing patch 300 to
  600 m away along the grid, or the longest such pair); each world's canonical
  file places the obstacle memory's fixed box over the world (the box is a
  location constant of `urban_mvp.yaml`); the `sim-cave-*` and `sim-finals-*`
  targets and scripts; the true pose recorded in the map frame; the mission
  check judged without the urban route volume (the acceptance metrics, the
  mean speed and the dynamics with every single-vehicle mission check, the
  memory snapshot only where a volume is stated); the preparer finds a bundle
  whose world sits under `source/`. The finals world: the stereo set five of
  five at B, the lidar nine of ten, every landing a contact on the round
  tunnel floor (K30 knows a flat floor); the cave: the stereo estimate 3 to
  12 percent off in scale and the autopilot's resets closing the navigation
  (K1), the lidar set lost to the open air above the entrance (no void for
  the lidar set) — the register's rows of 2026-10-31, the owner's calls.
- Navigation (K1): a frame reset the stack cannot repair revokes the resident
  horizon at once and the offboard brakes at the stack's deceleration; before,
  the navigation closed silently and the horizon ran to the end of its lease
  (r2584 met a tunnel wall at 8.6 m/s 2.3 s after a 7.5 m reset at cruise).
  The urban acceptance on the repaired code: stereo five of five without
  contact (B 1.75 to 3.80 m, four misses the estimate's), lidar five of five
  (B 0.14 to 0.76 m).

## v0.7.0 (2026-10-31)

The MPPI engine beyond CUDA: the rollout model is one body for every backend
(`src/mppi/mppi_rollout_body.hpp`), the CUDA kernels wrap it, a CPU engine runs
it in plain loops and a Vulkan engine runs it as compute shaders (the body
written once more in GLSL, since a shader cannot share C++), the three held to
each other by parity tests on the same inputs (CPU against CUDA 3.4e-6 m/s^2
on the controls, Vulkan against CUDA 1.4e-6; the bounds the measured spread,
never loosened). `MPPI_ENGINE=cuda|cpu|vulkan` chooses the engine of a flight;
CUDA stays the flight's default and its tick is unchanged (22.7 / 32.0 ms
against 23.1 / 31.1 before). On the RTX 3060 the Vulkan population costs 1.4 to
1.6 times CUDA's (10.8 against 6.8 ms at 8192 rollouts) and flies both sensor
sets (the lidar five of five, the cameras five of five without contact, r2484
to r2494); the CPU engine is a measurement, not a flight engine (114 ms a tick
at 256 rollouts). The package builds without Gazebo and without CUDA, and the
arm64 onboard image passes 154 of 156 unit tests under emulation. The ModalAI
VOXL 2 (roadmap item 37) is checked layer by layer against ModalAI's
documentation, with what needs the board registered: its PX4 carries the
uXRCE-DDS path the stack uses, ROS 2 Foxy is native and a newer ROS 2 runs in
Docker, the Adreno 650's rollout count and its 64-bit integers are unmeasured.
This is readiness by documentation, not support of the board: no VOXL 2 has
run the stack.

Beside it: the real vehicle's imperfections fly in every acceptance flight
(the IMU's bias walk, the rotors' vibration, the calibration's residual, a
driver's stamps; item 35), and under them the stereo set's estimate turns 0.2
to 2.0 degrees a flight and misses the goal's 2 m in about one flight of five
(the register's row; roadmap item 40 is its repair); the simulator can wait for
the onboard loop (a budget relay and a step controller, item 36; two flights
with the same seeds still part at 9 s); the lidar-inertial estimator starts in
a very large hall (K51); the heat source on the lidar set (item 32); the dark
void (item 31); the reference estimators on real recordings (item 25); the
lidar estimate held level and in height (K45); the flight on a core set of the
host (A4). The speed requirement became a target mean, the measured one of the
acceptance configuration under the imperfections profile, 1.16 m/s on the
stereo set and 2.28 m/s on the lidar, with 20 percent of room for work and a
record in the technical debt for every series under it (R3, the owner's rule
of 2026-10-30).

Validated on Urban Circuit Practice 01 (`environment-assets-urban-v1`) on
9709503f, without GNSS, no static map, the clear location, the imperfections
profile on, the CUDA engine at 8192 rollouts: the 3D lidar five of five,
complete and collision-free, 2.155, 2.397, 2.369, 2.523 and 2.284 m/s (mean
2.346, above the target 2.28) with the true position 0.38 to 0.58 m from the
goal (r2531 to r2535); the stereo set five of five collision-free and complete
(r2521, r2523, r2524, r2526, r2539), 0.996, 1.279, 1.163, 1.359 and 1.310 m/s
(mean 1.221, above the target 1.16; r2521 14 percent under it, within the 20
percent of R3), the true position at the goal 2.56, 1.18, 1.72, 3.05 and 1.33
m: two of five beyond the 2 m, the estimate's heading drift under the profile
(the register's row, item 40), not a contact. Nine attempts were voided on the way by the
real-time factor under the verdict's floor (A7: r2522 at 0.79; r2525, r2527 to
r2530, r2536 to r2538 stopped by the watchdog at 0.64 to 0.69) and flown again;
the series is in `log/tools/release_v070/series.txt`. The package version is 0.7.0 (0.6.0 was
never written into `package.xml`). No recording and no post go with this
release.

The goals of 2026-10-24 (six parts) and 2026-10-29 (four parts), on main from
v0.6.0 to this tag:

- **The target mean speed** (specification R3, the owner's rule of 2026-10-30): the programme targets the measured mean of the acceptance configuration, 1.16 m/s on the stereo set and 2.28 m/s on the lidar under the imperfections profile, in place of the floors 1.2 and 2.0; during work a flight may fall up to 20 percent under the target (the mission check fails under 0.93 and 1.82 m/s and notes every flight under the target), and a series under the target is recorded in the technical debt as an attempt to return ("Attempts To Return To The Target Mean Speed").
- **The MPPI engine beyond CUDA, way B** (roadmap item 28 step 2; specification K54): the Vulkan engine, `MPPI_ENGINE=vulkan` and `mppi_engine`: the rollout body once more in GLSL (`src/mppi/shaders/mppi_rollout.comp`), the noise and the weighted update as shaders compiled by `glslc` at build time and carried in the library as SPIR-V words, the CPU engine's tick on a population device (the host loops or the Vulkan device), the container seeing the host's Vulkan ICD (`scripts/container_run.sh`), `vulkan_probe` and `mppi_engine_benchmark`. Parity against the CPU and CUDA engines within 4.4e-6 and 1.4e-6 m/s^2 (`mppi_vulkan_engine_parity_test`); the population 1.4 to 1.6 times CUDA's time on the RTX 3060; ten flights (the lidar five of five at 8192, the cameras five of five without contact at 2048, the misses the estimate's under the imperfections profile). Roadmap item 37 (VOXL 2) checked by ModalAI's documentation layer by layer, what needs the board registered.
- **The MPPI engine beyond CUDA, way A** (roadmap item 28 step 2; specification K54): the rollout model is one host-and-device body (`src/mppi/mppi_rollout_body.hpp`) that the CUDA kernels wrap, and `MppiCpuEngine` runs the same stages on the host behind the engine interface `MppiEngine`; the controller makes the engine by `mppi_engine` (`MPPI_ENGINE` of a flight: cuda or cpu); the host library and the planner's component build with `DRONE_CITY_NAV_ENABLE_CUDA_MPPI=OFF`; the parity test holds the engines to 3.4e-6 m/s^2 on the controls and 2.4e-6 relative on the weights; the CUDA path's tick unchanged (r2483), the CPU engine flown at 256 rollouts as a measurement (r2482, 114 ms a tick).
- **The simulator waits for the onboard loop** (roadmap item 36; specification K53): the onboard budget measured on the counted flights (`tools/node_budget.py`) and carried by `budget_relay_node` (`BUDGET_RELAY=on`), which holds every output of the loop until it is as old on the simulation clock as the host of record measured it at its consumer, the bytes untouched (at a real-time factor of 1.0 it changes nothing, r2456 to r2471); `scripts/step_controller.py` (`STEP_CONTROLLER=on`) starts the world paused and seeded and advances it 20 ms at a time, each step acknowledged by every onboard node (`step_ack_enabled`, off by default) and the pilot, so the host cannot slow the flight; two flights with the same seeds still part at 9 s (`tools/flight_diff.py`), registered with the sources that remain inside a step.
- **The real vehicle's imperfections fly in every acceptance flight** (roadmap item 35; specification K52, F21): `IMPERFECTIONS=nominal` with `IMPERFECTION_SEED` (the run's number in `tools/series2.sh`) puts into the loop the IMU's bias walk (EuRoC imu0, as the runtime model's dynamic bias), the rotors' vibration at 55 Hz (NTU VIRAL eee_01, `drone_vibration_system`), the sensor set's pose turned by the calibration's residual (0.08 degrees), and the stamps as a real driver writes them (the IMU stream's jitter and gaps, the frames' 2 ms offset, the lidar sweeps' cadence), every magnitude read from its source by `tools/imperfections_sources.py`; `IMPERFECTIONS=nominal_<family>` flies one family, `tools/imperfections_series.sh` the series apart. Fifty flights without contact: the lidar set passes under the profile; the stereo set's estimate turns 0.2 to 2.0 degrees a flight against the truth and misses B in four flights of twenty-five, registered in `docs/technical_debt.md`.
- **The lidar-inertial estimator starts in a very large hall** (specification K51): its health reads the count of matched points (200 at least) beside their share (0.3), so a first scan whose far walls and ceiling give sparse points without planes is no longer refused; the dark hall is crossed on the lidar (r2367), the clear location unchanged (r2368 to r2373, 2.711 m/s the last).
- **The heat source on the lidar set** (roadmap item 32 step 4; specification K49): the Lepton-class core rides on the lidar too, read by `thermal_core_node`: the range from the lidar's hits in the hot cone without its weak returns, the fix or the body's size otherwise; the source held in the map until the core looks at it and reads no heat for a second; the memory reads the scan through the node, every ray that enters the held ball ending at its surface; the lidar-inertial pose carries its full orientation; the lidar set's heading follows its motion while it carries the core, at 0.8 rad/s at most (the estimator registers each sweep whole). Accepted 5 of 5 on the hot room (home by the topological proof) and the hot plume (B), the clear location unchanged. The stereo set lays the whole standoff ball from every stand (the near half left a side open, r2321), its groups flown again; the depth node's and the thermal reading's compiler and clang-tidy findings fixed.
- **The vehicle's yellow marker has no rotor discs** (the owner, 2026-10-27): the four discs at the arms' ends showed in the recordings and through the smoke; the plate, the beam and the disc on the ground stay.
- **The reference estimators on real recordings** (roadmap item 25; specification K50; `docs/localization.md`): a tool image apart from the flight image (`docker/Dockerfile.tools`, `tools/tools_image.sh`: OpenVINS without ROS, FAST-LIO's ROS2 branch on Jazzy) and the tools to run them (`tools/vio/openvins_euroc.cpp`, `tools/lio/rosbag1_to_record.py`, `tools/lio/fastlio_record.sh`, `tools/lio/record_report.py`); OpenVINS beside ours on EuRoC V1 (ours the equal or better but on the difficult sequence); NTU VIRAL's eee_01 through ours and FAST-LIO: a sweep stamped at its start loses the map at 228 s, stamped at its middle drifts 0.20 % of the path, FAST-LIO 0.42 % — the board's lidar driver stamps the sweep at its middle at least; `tools/vio/euroc_report.py` takes the relative error on the aligned estimate and the end after the start's alignment.
- **The heat source in the plume** (roadmap item 32 steps 1 to 3; specification K49, A13, K39): `HEAT_SOURCES` rides with `SMOKE_ZONES` and the smoke model's relay creates each source in the running world; the Lepton-class thermal core is back on the stereo set (cap 650 K) and the depth node reads its frame for a source (four pixels at 30 K over the median, the rig's numbers), ranges it by the nearer of the hits in the hot cone and a bearing-only fix over the vehicle's motion, else by the body's apparent size (a 0.3 m body assumed), lays the near half of the standoff ball (4.0 m and the range's error, filled on a 0.5 m lattice) as observed-unobservable marks, drops the returns through it, bounds the motion before it (the sensor's bound now caps the braking contract outright, K44) and says `HEAT_SOURCE` on the mission's events (HEAT SOURCE on the overlay); the truth is judged never within the standoff; the hot plume and the hot room are scenarios of their own, flown only for the item's acceptance, which passed 5 of 5 on each with the cold room crossed and the clear location unchanged (roadmap item 32 accepted on the stereo set; the lidar, which crosses the hot room without a core, takes the core with its reading still to build); the rig gained the source and the core's class (`tools/smoke_rig.py heat=`, `smoke_rig_report.py --heat`).
- **The onboard build and the rollouts the flight needs** (roadmap item 27 block 2 steps 1 to 3, item 28 step 1; specification K48): the package builds without Gazebo (`DRONE_CITY_NAV_ENABLE_SIMULATION=OFF`) in a Dockerfile stage without it, on CUDA 13 with the Orin's architecture 87 (amd64) and on arm64 under emulation without CUDA (`tools/onboard_image.sh`); `MPPI_ROLLOUTS` sets the controller's rollouts for a flight, and forty clear flights at 8192, 4096, 2048 and 1024 show the speed and the arrival holding to 1024 on the stereo set and to 2048 on the lidar, no contact in any, and the modelled body's grazes setting the counts by the rule at 2048 and 8192: the stereo set's count an Orin's GPU carries inside the tick (`docs/hardware_builds.md`).
- **The dark void** (roadmap item 31, specification K46, `docs/localization.md`): a black frame of the stereo pair under a light its driver reads sound, with nothing the pair matches within its confident depth and nothing the time-of-flight ring sees in the camera's field, is a measurement of emptiness to that depth. The stereo node publishes the void range; the braking contract's frame range stands behind it, and the vehicle crosses the void at the speed the depth admits (1.8 m/s against 0.5 before); the camera estimator past its unaided second is in the void, not dead reckoning: the pose stays sound to the autopilot, the ten seconds of K13 are not spent, the descent of K19 is not due, and a failed light in the void is dead reckoning from that moment. A goal in the void is reached within the estimator's published uncertainty (two sigma) plus 2 m, by the owner's rule of 2026-10-17; a goal with a surface within the reach at its end within 2 m as always. The scenarios `dark_void` and `dark_void_mid` (the hall of item 29 crossed at 14 m after a climb over the pad). Accepted on 2026-10-25: the wall's goal eight times (r2180 to r2187, 0.24 to 1.59 m by the truth), the hall's middle three times on dead reckoning alone (r2188 to r2190, 0.65 to 1.21 m against the allowance of 5.6 to 6.6 m), no contact, no hold through the void, no descent; the lidar cannot start in the hall (its estimator matches 0.18 of its first scan, under its 0.3 line) and was not flown.
- **The lidar-inertial estimate held level and in height** (specification K45, `docs/localization.md`): the registration prices the autopilot's attitude as a prior on roll and pitch and the vehicle's barometer as a prior on z, the estimator levels itself on half a second of rest, and the gravity it propagates with is the IMU's own. The estimate's height ran -0.85 to +0.77 m from the truth over 22 flights of 2026-10 (the map's level drifted, and once level it walked); on the ten lidar flights of the acceptance it runs within -0.21 to +0.22 m over the ten lidar flights of the acceptance (r2156 to r2160 and r2168 to r2172: a standard deviation of 0.046 m, the 99th percentile +0.13 m, no sample beyond 0.25 m). K27's half-metre allowance now covers the lidar estimate's error with margin (one cell was tried and reverted, by the goal's own rule), and R3's lidar figure is 2.0 m/s by measurement (2.18 to 2.83 m/s: r2156 2.743, r2157 2.375, r2158 2.825, r2159 2.426, r2160 2.209, r2168 2.329, r2169 2.181, r2170 2.188, r2171 2.593, r2172 2.459), the owner's rule that the expected speed is the real one. The estimator's cost is unchanged (0.230 cores p50 over ten flights against 0.224 over the five base flights).
- **A flight on a core set of the host** (specification A4): `FLIGHT_CPUSET` confines the whole flight container (the simulator, the autopilot, the onboard nodes) to a set of the host's CPUs through docker's cpuset, the subsystem masks are derived from the CPUs the container may run on, the set is recorded in the manifest, the quiet-host gate reads the set's own CPUs, and the series fly on `0-13` of the development host (seven physical cores: six held the camera flight in five of six attempts with two R2 misses in five, seven in five of five on both sensor sets; under a load of two workers at 100 percent on the other cores the camera flight three of three at 0.92 to 0.99 and the lidar three of three at 1.00; under an unpinned load of two workers the set's two camera flights counted at 0.89 where the whole host lost one of three to a real-time factor of 0.74) unless told otherwise, so that the owner's work on the other cores no longer voids a flight. `tools/cores_series.sh` and `tools/cores_series_loaded.sh` fly a group on the set, the latter under a controlled load. `tools/process_cores.py` reads a flight's cost by process.

## v0.6.0 (2026-10-24)

Smoke in the simulator, and what each sensor set makes of it. Smoke is a
model every sensor reads (A13): the stereo pair sees through moderate smoke
to a few metres and nothing through a dense plume, the time-of-flight ring
returns from the smoke around the body, and the 3D lidar reads a dense plume
as a surface from 20 m and the walls through thin smoke as its last echo. On
the lidar the detection is the sensor's own and holds anywhere: an echo weak
against the scan's own surfaces, with weak neighbours, is an aerosol and the
memory's fail evidence (K37); a plume beside the route is flown round, a
hall of moderate smoke is crossed at the speed the visibility allows (K43),
and a plume that closes the only way sends the vehicle home on the proof
that the goal is unreachable (item 19's proof, flown in item 24). On the
stereo set a detector of smoke itself was not reached: the scattered light
of a dense face under the carried lamp does not separate from a lit blank
surface or the veil of thin smoke in the pair's frame, so what stands is a
detector of the pair's lit silence near the vehicle, confirmed by the travel
toward it or by the pair's reach collapsed in the plume's halo (K44). It
passes the blocked corridor five of five on this location (r2049 to r2053,
the plume laid 1.8 to 3.9 m before the face) and lays no false plume on the
clear flights, but it reads a close lit wall as a plume now and then, its
reach is the lamp's 3 m and its thresholds are this location's: it is not a
smoke sensor and is off by default (`smoke_face`, `SMOKE_FACE=true` turns it
on; measured to cost the clear flight nothing). By the owner's rule of
2026-10-24 the ordinary flight is the clear location and no smoke flight is
flown; the smoke stays in the simulator and in the vehicle, and the smoke
scenarios stay as the record of their measurements. A dark place is told
from a failing light by the light's own reading and the time-of-flight ring
(item 29). Validated on Urban Circuit Practice 01
(`environment-assets-urban-v1`) without GNSS and no static map, on the clear
location: the stereo set ten point-to-point flights on d979c92d, every one
complete and collision-free with no failing line, 1.330 to 1.522 m/s with
the true position 0.58 to 1.64 m from the goal (r2066 to r2073, r2076,
r2079; five with the smoke face off, five with it on); the 3D lidar five on
0c299c17, every one complete and collision-free, 2.058 to 2.417 m/s (mean
2.270) with the true position 0.06 to 0.91 m from the goal, four of five
above R3's 2.1 m/s and two above 2.4, r2083 short at 2.058 with 23 s under 1
m/s at the tunnel's mouth, the lidar's known shortfall under the route
clearance law in the clear halls (K27, the register's rows on the lidar's
speed), so R3 keeps 2.1 (r2080 to r2084). The smoke flights that accepted
the detectors: on the stereo set the blocked corridor r2049 to r2053 and the
ordinary smoke flight r2054 to r2058 on 71d03da5; on the lidar the ordinary
smoke flight r1983 to r1987, the smoky rooms r1675 to r1679 and the blocked
corridor by the proof r1616 to r1620. Roadmap items 18, 23, 24 and 29 close
with it. The camera estimator lost two defects on the way (K28, K33) and the
pair's noise is in effect (A12). No recording and no post go with this
release.

The smoke-and-light goal (roadmap items 18, 29, 24 and 23; 2026-10-13 to 24):

- **Smoke in the simulator** (roadmap item 18 stage 1, specification A13): `SMOKE_ZONES` puts boxes of white smoke in the location, and every sensor is read through a smoke model (`simulation_smoke_sensor_node`): the pair by the carried light scattered in the smoke and the scene seen through it, the time-of-flight ring and the lidar by the lidar equation; the places are drawn in a recording's world half, not in RViz (2026-10-18: RViz shows no obstacle of the truth, only the vehicle's memory). Gazebo's particles were measured and set aside (unlit, their scatter ratio inert, their scene fog acting on nothing). A plume is silence to the pair, the lidar returns from its face from 0.5 per metre, the camera estimator loses metres flying through it (`tools/smoke_rig.py`).
- **A failing light told from a dark place** (roadmap item 29, F18, K12, K14, K15): the light judged by its driver's reading of its output and by the time-of-flight surfaces its frame shows dark, the frames alone only without a reading; under a light read sound a dark place marks nothing and is crossed at the speed the memory's observed range admits. The large dark hall (`./scripts/sim_dark_hall_headless.sh`, `tools/render_flight.sh dark-hall`): crossed three times to its goal by the truth with videos; the light's failure judged 45 s sooner than by the frames. A never-aided camera estimator starts afresh at the declared pose instead of on the autopilot (K28); a dark world's background is black; every headless flight records its true pose.
- **The stereo pair under its noise** (K7, K35): the noise mask by brightness, the matcher's speckle window 400 px, a hit alone in its voxel no surface; the confident depth 5.2 m; the ordinary camera flight 1.429 m/s (its blocked-route creep on the matcher's strays gone), the recording checker reading a dark picture's own changes.
- **A silent direction of the stereo pair** (roadmap item 18 stage 0b, F13, K36): the pair's silence on the heading, with a matched rim within reach round it, bounds the braking contract's range by the rim's depth; never marked in the memory from one frame (flown, that closed the dark location). A uniform panel enters the memory by its hits: ten panel flights without contact, 44 to 106 percent of the face held.
- **Smoke and the lidar in the memory** (roadmap item 18 stage 0, K37): weak returns among weak returns are an aerosol and a small bundle of missing returns in a near flat border a dropout, both the memory's fail evidence; the smoke relay reports a return's intensity as a driver would. The dropout by material is designed, not verified.
- **Smoke detected, a thermal core** (roadmap item 18 stages 2 to 3, K38, K39): the ring's weak returns are smoke and fail evidence, their share published; thermal stereo measured to give no depth in the simulator, one Lepton-class core mounted as a detector. The smoke scenarios: `sim-urban-smoke` (plumes beside the route) and `sim-urban-smoke-blocked` (the north corridor closed).
- **The recording shows the smoke** (K26): the location's zones as see-through boxes in the world half, the vehicle's own left frame after the smoke relay as an inset of the follow view, and the grey memory cloud named darkness or smoke.
- **Smoke is the location's property** (F4): the ordinary flight, and so every acceptance flight, crosses the west hall of moderate smoke and passes the dense plumes beside its route (`LOCATION_SMOKE_ZONES`); the clear location is the reference scenario `sim-urban-clear-*`; the ordinary flight's run cap 900 s and its route volume and memory snapshot the west hall's. Accepted on both sets (r1730 to r1739): the stereo set 1.26 to 1.40 m/s, the lidar 1.92 to 2.48; the lidar's speed requirement is K43's 2.1 m/s since (R3), met by two of five, the shortfall the lidar's own in the clear halls. Withdrawn from flight on 2026-10-24 (the owner's rule, F4): the ordinary flight is the clear location again, and no smoke flight is flown; the smoke and the vehicle's handling of it stay, proven by the unit tests and the flights up to 2026-10-24.
- **The vehicle's yellow marker has no arms** (the owner, 2026-10-18): the two bars along the vehicle's axes are gone, the plate, the rotor discs, the beam and the disc on the ground stay. The front bar's end stood 0.3 m ahead of and under the stereo pair, and the evaluation depth cameras the smoke relay reads the veil's depth from rendered it although the pair's own mask hides that layer, so every frame in smoke showed a pin-shaped hole in the veil where the floor came through (r1745).
- **The thermal core off the vehicle** (F4, R6): the FLIR Lepton class core of roadmap item 18 stage 3 published a share no decision read; it leaves `stereo_tof_v1`, the relay and the depth node, and returns with roadmap item 32 (a heat source in the plume) with a reading and a rule.
- **The simulated pair's principal point at the pixel centres** (K33): half a pixel in from the frame's centre, 0.08 degrees of pitch and yaw that had the camera estimate rise 0.10 to 0.24 percent of the path in every flight.
- **The camera estimator's heading no longer walks** (K28): the first step after the declared pose spans the frame's latency and was read as a hole in the IMU stream, which gave the heading 9.5 degrees of uncertainty for the whole flight; a short hole is now the samples' spacing. Two of five flights through a smoky room and two of seventeen clear ones had missed the capture radius by it.
- **Through moderate smoke** (roadmap item 23, A13, K37, K43): the relay's lidar reports its last echo over the threshold (a driver set to last return), reads walls 8 m on through 0.1 and 0.2/m, and reads a ray in steps that follow the zone's density; the smoke's own return under 0.01 of a matte surface's intensity is a miss and no evidence, so a room of thin smoke is flown through, dense smoke still a prohibition; `sim-urban-smoke-rooms-*` fills the west hall and the tunnel's mouth with 0.1/m, `tools/room_memory_truth.py` reads the room's memory against the truth. The lidar reaches B in five of five at 2.16 to 2.53 m/s and the stereo set in five of five at 1.24 to 1.37 once its heading (K28) and its principal point (K33) were repaired; the speed under smoke is the requirement K43.
- **Item 19's proof flown, item 24 closed** (roadmap items 18 and 24, K16, K37, K42, A13, F15): the lidar's smoke echo over its pulse's range gate against a 10 percent surface, so a 3/m plume returns from 20 m; a scan of smoke alone an aerosol; the proof's floods through the voxels the body's radius fits in; a ray grazing a plane of the grid carves nothing of a surface. The blocked flight gives the goal up by the proof on the lidar in ten of ten and the vehicle flies home.
- **The smoke face** (K44, F19, 2026-10-19 to 24): the stereo set sees dense smoke ahead as an obstacle. The frame's largest region of lit silence of a plume's size, matched through at a quarter percent at most, is the plume once the vehicle's travel confirms it: its rim comes nearer and its size grows with the approach, the veil of thin smoke and the lit floor of a hall do not (the motion tells them apart, no look of the region does). Its rays enter the memory observed unobservable from 1.5 m before the face, the halo that blinds the pair, to 1.5 m beyond, and the motion is bounded 1.5 m before it (a bound fallen to nought is a stop, not an absent bound); the ring's silence through lit silence is not read as free; dark silence is a shadow (F13). Seen from inside its halo's edge, where the travel confirms nothing, the plume is laid at once: the pair's reach fallen to 4 m while a lit silence of half the frame fills it (the thin hall's dark frames keep hits at 5 to 8 m). The acceptance on the final rules (71d03da5): the blocked corridor 5 of 5 (r2049 to r2053), the ordinary flight 5 of 5 (r2054 to r2058), the clear location 5 of 5 (r2061 to r2065), the lidar 5 of 5 (r1983 to r1987). The recording's camera inset twice as large (K26). The blocked corridor on the stereo set: the face closes it, the planner searches for another way, and the vehicle comes home on its light's charge (the scenario launches with 720 s of light, A8), since a 5 m lamp cannot prove a dark location's way closed; on the lidar the proof as before. Measured on the smoke rig's new corridor (`tools/smoke_rig.py corridor=`, `tools/smoke_signature_report.py`). The way round a plume is the planner's and a corridor a plume fills is closed by item 19's proof. Off by default since 2026-10-24 (the owner's rule): the depth node's `smoke_face` parameter, `SMOKE_FACE=true` in a flight's environment turns it on; on the clear flight it costs nothing measurable (five flights off, mean 1.417 m/s, against five on, 1.432; no false lay in either).
- **No ladder in smoke** (K40 withdrawn, the owner, 2026-10-18): the stage-4 ladder of item 18 (the back-out on dead reckoning, the 30 s hold out of the first plume, the goal given up for the start out of a second, `trigger=smoke`) is gone whole, with its words in the overlay. The vehicle has no notion of a closed way, only of free space: smoke is a measurement that makes space not free (K37, K38), the way round a plume is the planner's, and a goal is given up by the proof of item 19 alone. The blind frame of K12 and the ladder of K19 stand as before; the frame judged blind by its own share of its range (the measured range's floor was over the line since K7's 5.2 m) stays. Open: on the stereo set the proof cannot close a corridor a plume fills, so the blocked scenario is met on the lidar alone (`trigger=topological`).
- **The pair's noise in effect** (A12): about a level on the dark location's greys, a small sensor's shot noise there, where the setting had given a tenth of one.

The technical-debt goal before roadmap item 18 (2026-10-10 to 13), on main up to bc7c16a9; not a release.

- **The pilot's authority and the mission's end** (roadmap item 27 block 1, specification K29 to K32, K34): the stack never arms the vehicle or switches its mode; every mission ends landed and disarmed; the operator's commands stop, land, home and goal; the main battery weighed against the way home; a PX4 parameter set for a real vehicle. The simulation's evaluation pilot (`scripts/sim_pilot.py`, `PILOT_EVENTS`, `PILOT_RC`).
- **The camera estimator restarts in flight** after a hole in its IMU stream, on the autopilot's pose (K28; `IMU_FAULTS=holes`).
- **The light's fade is read** before the dark (K15), and the time-of-flight ring keeps surfaces off the body from the first moment of dead reckoning through the level descent (K19).
- **The way home in one mission epoch** (K20).
- **The long flight under failures no longer stands near B below real time** (P10): the planner's feasibility search keeps the edges the raw sweep rejected until the world changes near them.
- **The stereo pair by its calibration, the estimator on EuRoC MAV** (K33, roadmap item 25): Vicon room 1, ATE 0.046 to 0.115 m.
- **A flight recorded without slowing it** (A11): flown at real time with no window, its pictures rendered afterwards from a bag of what RViz shows and its true pose and light records (`tools/render_flight.sh`).
- **The lidar-inertial registration cheaper**: 18 ms at the median and 35 at p95 in flight against 43 and 80, the same result.
- **Repository**: the 2D memory class and the 2D raw transport removed; eight sources split under the cap; the lidar-inertial recovery's search reach; the tools `phantom_blocks.py`, `closure.py`, `stall_report.py`.

Accepted on the final code (4736b07e): cameras 1.651 to 1.764 m/s (mean 1.714), every check; lidar 2.046 to 2.607 (mean 2.333), two of five under 2.4 on K27 (the owner's number); the recording rendered afterwards ok (r1448; r1409 on 6a4fc785); the light lost and the loss beside a wall five times each, the light's failure, the IMU holes and the low battery once each, whole. On bc7c16a9: B and back three of three at 0.6 and two of two at 1.0, the light's failure five times; no contact.

The owner's trials after it (2026-10-13): the lidar's own allowance below in K27 gained nothing and was reverted (the shift above is what costs the lidar, measured); no plan is flown on dead reckoning in the dark (K19, 50203340), kept after its flights (the worst blind phases gone); the track record carries the frame's own range. A registry of hardware builds for a real vehicle ([docs/hardware_builds.md](docs/hardware_builds.md)). The MPPI engine without CUDA weighed and measured: a CPU cannot carry its rollouts in flight, another GPU interface could, and the Jetson too will fly fewer rollouts (roadmap item 28). Telling a failing light from a dark place by the light's own reading and the time-of-flight ring decided (roadmap item 29, F18). The owner's design questions answered ([docs/design_questions.md](docs/design_questions.md)). The airframe's size weighed against the routes flown (roadmap item 30); the stack's body is found 0.16 m larger than the x500's rotor tips (the register).

## v0.5.0 (2026-10-10)

Flight in degraded visual conditions: the location has no light of its own,
the vehicle carries the only one, and that light flickers, fails, runs out of
charge or goes out for good. The vehicle judges its light by what its own
camera sees, flies home when the light is unreliable or the charge no longer
covers the way back, and when it is blind for good it descends level on the
IMU and lands. Darkness the camera looked into is a measured prohibition,
told apart from a surface. Every flight is recorded whole in real time with an
RViz overlay of what the vehicle knows and decides. Validated on Urban Circuit
Practice 01 (`environment-assets-urban-v1`) on the stereo set without GNSS, no
static map, no lidar: five point-to-point flights on 5dd839b4, every one
complete and collision-free with no failing line, 1.58 to 1.77 m/s with the
true position 0.79 to 1.79 m from the goal at its acknowledgement (r1205 to
r1210). Roadmap items 17, 19 and 20 close with it.

Recordings of this release, the whole flight uncut in real time, the world on
the left and RViz on the right:

- Point-to-point through the dark building, 420 m:
  <https://youtu.be/WlpePGmt19A>
- The light lost mid-flight, dead reckoning, blind descent, landing:
  <https://youtu.be/ED4aYhnpKRs>
- The light failing, judged unreliable, the way home:
  <https://youtu.be/PhPgzjhcdpQ>
- A 240 s light battery, the turn home in time:
  <https://youtu.be/QMme-iyhJrc>

- Roadmap item 17: flight in degraded visual conditions
  ([docs/scenarios.md](docs/scenarios.md), [docs/camera_perception.md](docs/camera_perception.md)).
  The location's light is off for good; the vehicle's carried light is the
  evaluation's, with three profiles: `moderate` (the norm of every flight: short
  dimming every few seconds, dark never longer than 2 s), `severe` (outages
  growing to 4.5 s every 8 s) and `lost` (gone from the forty-fifth second),
  and an optional charge in seconds. The camera stream's own failures (frames
  lost, frames late) are injected the same way. What the stack does with it:
  - The braking contract reads the forward frame's light and its observed
    share: a frame the contract reads as blind holds the vehicle where it
    stood (specification K9, K15), and the carried light is judged unreliable
    after one outage of 3.5 s or 60 percent of dark in two minutes (K12),
    which gives the goal up for the start.
  - Dead reckoning (K13): past its 1 s unaided timeout the visual-inertial
    estimator keeps a sound pose for 10 s more, declared as such, its height
    held to the barometer's change and its horizontal velocity bounded by the
    rotors' drag; then it falls silent and the autopilot's own failsafe acts.
    A reading across the rotor axis beyond any flight's drag is left out: a
    body landed on a slope reads the ground's friction there, which the model
    took for 21 m/s (r1194).
  - Darkness is not unknown (K14): a blind frame held for 2.5 s marks the
    frustum it looked into as observed unobservable, a prohibition as a
    surface is, cleared when seen through again; a blind frame's stereo
    returns never reach the memory; the memory tells an occupancy no measured
    return has hit from a surface and RViz draws it grey.
  - The blind landing (K19): three seconds into dead reckoning the offboard
    descends the vehicle level at 0.5 m/s in the autopilot's velocity mode and
    lands it; an estimator that sees again first takes the flight back.
  - The battery (K11): the goal is given up for the start when the charge
    left falls below 1.1 times the way home's estimate, one and a half times
    the path flown over the mean speed with a 20 s reserve; a flight launched
    without a battery never gives its goal up for it.
  - The crash judge (A9): every contact is a crash, the one exception a level,
    slow landing of the body on a floor while the offboard's blind descent
    goes on; a floor touched in flight is a crash (r1184).
  - The memory never forgets by time (K10, the owner's decision); the sensor
    mount is repaired, the memory no longer a false layer 0.24 m above the
    truth (K22).
- Roadmap item 19: a goal proven unreachable sends the vehicle home. The
  mission monitor floods the obstacle memory from the vehicle every 10 s
  (`goal_reachability_proof_3d`) and, on a closed component, replaces the goal
  with the start through the objective channel; the arrival at the start is a
  goal's arrival like any other. Implemented and held by unit tests; the proof
  has not fired in a flight yet (every return flown was the light's or the
  battery's), which roadmap item 24 closes with item 18's blocking scenario.
  The visual-inertial estimator relocalizes on its own map, 0.2 to 0.7 m at
  the return.
- Roadmap item 20: the simulation slowed and the flight recorded with nobody
  at the desk. Every onboard timer runs on the node clock (K24);
  `REAL_TIME_FACTOR` is a parameter of the run, 1.0 unless set, never above
  (K25); the host's verdict counts a flight only when the simulator held the
  factor it asked for and the estimator's pose age stayed under 300 ms (A7).
  `tools/record_flight.sh` records a flight at 0.6 through a GL capture shim:
  the whole flight, every frame re-timed to its moment on the simulation
  clock (no frame further than 0.5 s from it, A11), the windows below the
  others and minimized by themselves; `tools/fly_until_valid.sh` and
  `tools/record_until_pass.sh` fly again under the host's load.
- The RViz evaluation overlay (K26, [docs/rviz.md](docs/rviz.md)): the
  mission's events on a topic, and over the view what the vehicle decided,
  `LIGHT` (what the harness set) beside `SEES` (the share of its range the
  vehicle's own frame grants), `CHARGE`, and the estimate's trail (white)
  against the truth's (green). The evaluation reads the stack; nothing of the
  stack reads the evaluation.
- The clearance law carries the estimate's vertical error (K27): the body's
  clearance is measured where the estimate puts it and 0.5 m lower and
  higher, so a motion the estimate holds 0.3 m above a floor stops before
  it. The camera estimator's height runs 0.3 to 0.6 m from the truth with or
  without dead reckoning. The cost: the acceptance's mean speed 1.70 m/s
  against 1.90 before it.
- The offboard node is split into a header and three sources; its mode stream
  goes on through a planner-loss hold (without it the autopilot left offboard
  before the hold's landing).
- Set aside by the owner (A8): the long flight to B and back, and the
  goal-outside flight until item 19's proof is flown. The lidar is not
  recorded (its picture is black). The cooperative mission waits for item 15.
- Known risk, kept by the owner's decision
  ([docs/technical_debt.md](docs/technical_debt.md)): the blind landing holds
  no horizontal position and lands where the vehicle drifted to; of twelve
  blind landings in the dark, nine stood, one met a ledge with a rotor
  (r1181) and two tipped on uneven ground four seconds after a level touchdown
  (r1192, r1193).
- Validated with `environment-assets-urban-v1` on 5dd839b4 (the release's
  stack; aaf105c2 adds the evaluation's fixes and the documentation).

## v0.4.0 (2026-09-20)

Flight with no map, no GNSS, no magnetometer and no lidar: the vehicle
navigates a multi-level 3D building on a forward stereo pair and two
time-of-flight sensors, and a visual-inertial estimator on that same pair is
its position and heading. Both are the defaults of every single-vehicle
flight; the 3D lidar and its estimator stay available on request. The release
also carries the goal-in-truth requirement in the mission check, the camera
simulation holding real time, and the removal of the interception missions and
the airborne radar. Validated on Urban Circuit Practice 01
(`environment-assets-urban-v1`) with no static map, on 7e95336e: r579 to r583
on the stereo set without GNSS and r584 to r588 on the 3D lidar without GNSS,
ten flights of ten complete and collision-free with no failing line. Roadmap
items 9, 14 and 16 close with it.


- Roadmap item 16: flight without GNSS, without the magnetometer and without
  the lidar. A visual-inertial estimator on the forward stereo pair (a stereo
  multi-state constraint Kalman filter on Eigen alone with first-estimate
  Jacobians, `visual_inertial_odometry.hpp`; a Lucas-Kanade feature tracker
  with the gyroscope's prediction; `visual_inertial_odometry_node` inside the
  process that owns the pair's images) replaces them as the autopilot's
  external odometry. `LOCALIZATION_PROFILE=visual_inertial` is the default
  wherever the stereo sensor set is the default; the lidar keeps
  `lidar_inertial`, `gnss` is a request, and the multi-vehicle launches stay on
  `gnss` until the vehicles share a frame (item 15). `visual_inertial_shadow`
  runs the estimator beside GNSS for comparison. See
  [docs/localization.md](docs/localization.md). Accepted on 7e95336e by two
  series of five flights, none with a crash or a failing line: the stereo set
  without GNSS on the defaults at 1.48 to 1.79 m/s with the true position 0.47
  to 1.42 m from the goal at its acknowledgement (r579 to r583), and the 3D
  lidar without GNSS at 2.42 to 2.67 m/s (r584 to r588). This closes roadmap
  items 16 and 9; 7e95336e is the release candidate.
- The mission check fails a flight whose goal was not reached in truth: at
  every goal acknowledgement the true position must be inside the 2.0 m
  capture radius. The estimator's health and its error against the true pose
  are notes.
- The simulated autopilot stamps on the simulation clock (`UXRCE_DDS_SYNCT 0`,
  `px4_clock_is_ros_clock`), the pair's images are taken from Gazebo inside
  the matcher's process (`gazebo_stereo_depth_node`), and the GPU is polled
  every ten seconds: a camera flight holds a real-time factor of 0.93 to 0.97
  and the autopilot no longer reacquires its timestamps (17 to 0 per flight).
- Fixed: a planning tick could last 2.5 s beside a wall the envelope touches
  (the latest scan's returns, a centimetre apart, each walked against the
  departure at every body position); the scan is thinned to the nearest return
  per 0.05 m cell. Every planning tick that ends without a horizon now names
  its reason. Also fixed on the camera profile: a steep motion judged with the
  forward sensor's margin, a memory revision published under two stamps,
  low-speed refusals of the unseen-motion rule, and a heading frozen while an
  arrival rests the vehicle.
- Roadmap item 15 stage 0: the interception missions, the airborne radar and
  the grid-city world they flew in are removed from the repository. Gone are
  the radar simulators, trackers, interceptor guidance, target assignment, the
  interception referee and its truth boundary, the non-cooperative avoidance
  pipeline and its controller parameters, the grid-city world specification
  with its generated SDF, occupancy, ESDF and topology artifacts, the world
  generator, the interception and grid-city scenarios, and their make targets,
  wrapper scripts, messages, tests and documentation. The shared multi-vehicle
  infrastructure that the cooperative mission uses is kept under neutral names
  (`multi_vehicle_scenario.py`, `multi_vehicle_spectator_node`,
  `multi_vehicle_diagnostics_mux_node`, `multi_vehicle_truth_launch.py`), and
  `VehicleDestroyed` keeps only the civilian role and the two physical death
  causes. What remains is the imported Urban Circuit Practice 01 environment
  with its point-to-point and cooperative traffic missions. The `Completed`
  roadmap entries 1 to 5 and 6.1 stay as history, each marked as removed.
  Confirmed by five urban point-to-point flights of five on one commit (r448
  to r452, lidar-inertial profile, 2.58 to 2.94 m/s, no crash); the
  cooperative mission is not flight-verified after the removal.
- Fixes the confirming series needed: the four general tick diagnostics lost
  with the interception ones are restored; the autopilot's estimator sources
  are set before EKF2 starts, so it no longer fuses GNSS height for its first
  90 ms and resets the height by 7.84 m at takeoff (r439); a refused stop
  leaves the vehicle on its still valid resident trajectory when the braking
  path itself is blocked, instead of a blind straight brake into the wall
  (r440, r445); the lidar-inertial submap evicts its oldest keyframe without
  rebuilding the voxel hash, so a scan's cost no longer grows with the submap
  (r447: 155 to 266 ms a scan, external-vision fusion lost, crash; r448 to
  r452: at most 99 ms at 82 to 92 thousand points).
- The speed policy's stopping laws answer for the vehicle as it flies. The
  limits that depend on a distance (clearance, route clearance, blocked
  route, curvature, goal, route endpoint) are the exact jerk-limited slowdown
  from the measured forward acceleration, and the evidence-facing ones also
  charge the measured delay of the loop behind a falling reference
  (`reference_tracking_lag_s`, 0.3 s). A law of instantaneous deceleration
  let the vehicle accelerate under a falling limit and cross it inside its
  braking distance (r320, r440): 7 to 15 crossings a flight before, 0 to 2 in
  the series r470 to r474.
- A moving vehicle is offered the certified stop before any revocation,
  whatever ended the replacement, and the stop no longer depends on the
  cycle's route-bound validation world. Certified stops flown a flight: 9 to
  21 against 0 to 2; blind brakes of the offboard above 2 m/s: 1 to 4, none
  above 3.5 m/s and nearly all taken over by a certified stop within 0.8 s,
  against 3 to 11 up to 5.9 m/s. What remains is the stop refused for the
  clearance of its rest pose.
- The lidar-inertial estimator reads the scan to the sensor's whole 35 m, so a
  street longer than 30 m no longer leaves the registration without a
  measurement along it (r461: a 2.0 m slide of the estimate).
- Roadmap item 14, stages 1 and 2: `CAMERA_PROFILE=stereo_tof` mounts a
  forward stereo pair (1280 x 960, 120 degrees, 0.20 m baseline) and two 8 x 8
  time-of-flight sensors beside the lidar; `stereo_depth_node` recovers depth
  by semi-global matching and publishes it, with the time-of-flight zones, as
  rays that are hits, free rays or nothing; a second obstacle memory
  integrates them in shadow. Against the lidar memory its occupied voxels
  agree to 97 to 98 percent within one voxel and it finds 96 to 99 percent of
  the lidar's inside the third of the volume it observes. Camera flights run
  on the textured GUI world, at 7.5 Hz, on the `gnss` localization profile.
  The roadmap's speed estimates for the camera profile are corrected by the
  braking contract (6.4 m of confident depth admit 2.5 to 3.0 m/s).
- At the mission goal a moving vehicle is left to the goal hold instead of
  being offered a stop every second, which kept the mission from being
  acknowledged on the GNSS profile (r481).
- Roadmap item 14, stages 3 and 4, and its closure: the vehicle navigates on
  the stereo pair and the two time-of-flight sensors alone, with the lidar
  absent from its model, and that sensor set is now the default everywhere
  (`CAMERA_PROFILE=stereo_tof`, `NAVIGATION_SENSOR_PROFILE=stereo_tof`; the
  lidar profile is `CAMERA_PROFILE=none NAVIGATION_SENSOR_PROFILE=lidar`). The
  braking contract reads the range of the sensor whose field holds the motion
  (6.4 m forward inside 60 by 52.4 degrees, 2.8 m inside 22.5 degrees of the
  vertical), a gaze policy turns the heading to the motion, and a motion the
  vehicle does not face answers to what memory has observed along it. The
  launch's one obstacle memory is the vision memory; the raw world, the
  planner and the execution core are unchanged. Single-vehicle flights on the
  stereo profile use the `gnss` localization profile until roadmap item 16
  adds visual-inertial odometry. Accepted on one commit: five flights with
  the lidar absent (r506 to r510: mission complete, no crash, 1.48 to
  1.67 m/s against a 1.226 m/s gate, route availability 97.6 to 98.8
  percent, planner p95 152 to 158 ms) and five control flights of the lidar
  profile (r511 to r515: 2.65 to 2.82 m/s). The final series on the defaults,
  with no profile variable set and the horizon rule below in place (r523 to
  r527 on cd461d01): five of five, no crash, 1.17 to 1.57 m/s with one flight
  under the gate, route availability 98.2 to 99.2 percent. The multi-vehicle
  launch carries the same defaults and has not been flown on them.
- A published horizon may not carry speed along a motion its own planned
  heading leaves unseen, faster than memory admits along it
  (`firstUnseenMotionState3D` in the horizon assembler's candidate validator;
  the arrival search shortens a refused candidate to rest before that motion).
  r518: the simulator fell behind the wall clock, the autopilot's timestamps
  were reacquired and no horizon could be committed for 1.7 s; the resident
  horizon flew the route's turn at 2 m/s with the pair still facing away, into
  a structure memory first held 0.67 s before the contact. Camera flights see
  10 to 15 such reacquisitions each, lidar flights none or one. The rule costs
  about a fifth of the stereo profile's mean speed (1.48 to 1.67 m/s before
  it, 1.17 to 1.57 after).
- Three defects found on the way to the accepting series and fixed with their
  measured cause: a goal capture broken by one lost feedback sample could never be
  taken again over the resident hold 0.03 m away (r498: 185 s at the goal
  without an acknowledgement); a motion no sensor faced was admitted a blind
  1 m/s and met a wall 1 m away that no sensor had looked at (r500, crash),
  because the distance field treats unknown as free and the frontier law read
  the edge of its grid; and the controller-dynamics checks aligned their
  clocks on the assumption that the simulation runs in real time, reading
  43 m of lateral error on a sound flight at a real-time factor of 0.86.
- The evidence admitted for final execution revalidation is named for what it
  is, not for the sensor: `LatestSensorObstacleScan`, the `latest_sensor_*`
  parameters, topics and diagnostics, `VersionedLatestSensorEvidence3D`,
  `kLatestSensorRawCollision`. Names only; the admission rule, the freshness
  bound and the swept validation are unchanged. Launch overlays and
  parameter files that set `latest_lidar_*` parameters have to be renamed.
- The mission check learns the navigation sensor profile from the manifest,
  gates the stereo profile's mean speed at half of what its braking contract
  admits forward (1.226 m/s), and counts `stereo_depth_node` among the onboard
  processes (1.4 cores at p50).
- The mean flight speed requirement is restated by the project owner and is
  the only speed the programme targets: above 2.4 m/s on the lidar (was
  2.5 m/s) and above 1.2 m/s on the stereo sensor set (was the derived
  1.226 m/s), whatever localizes the vehicle. The mission check gates it so.
  Against it the final stereo series has one flight of five under the figure
  (r524, 1.165 m/s), and the lidar flights of r470 to r474, r511 to r515 and
  r528 one of eleven (2.32 m/s).
- Roadmap item 9 is restated by the project owner's decisions. Stage A is
  closed by the camera profile without GNSS, five flights on one release
  commit, each collision-free, complete and above 1.2 m/s, which is the
  series item 16 completes on. Stage B is done and renamed from "city" to
  "location": the imported DARPA SubT locations under CC BY 4.0, with Urban
  Circuit Practice 01 the validation environment of every acceptance series
  since item 12, are what the stage asked for; several start and goal
  placements and flights on the cave and finals worlds were not done and are
  no longer required.
- The mission check fails a flight on the project's two requirements only: no
  crash and the mission completed, and the mean flight speed; and on what
  says the flight was the one asked for (the stack came up, the manifest, the
  localization profile, no critical simulator error). Route availability and
  holds, ownership gaps, planner p95, the tick, the controller-dynamics
  measurements, the evidence age, the resource record and the route-volume
  witness are printed as `NOTE:` with their reference figure and no longer
  change the result.
- Roadmap item 16 is settled before implementation: a stage 0 that makes the
  camera simulation hold real time, a recorder of frames, IMU and truth, a
  stereo multi-state constraint Kalman filter on Eigen alone as the
  estimator, and completion by two series on one commit, five flights on the
  stereo set and five on the lidar, both without GNSS.
- Known on the stereo profile (r506 to r510, r523 to r527): the mean speed
  gate of 1.226 m/s is missed by one flight of the final five (1.165 m/s); the
  evidence age exceeds the
  600 ms the contract charges on about 1 percent of the ticks (624 to 832 ms
  at most) on a workstation that holds a real-time factor of 0.9; lateral
  tracking p99 0.262 to 0.320 m in three flights of ten against 0.25 m; the
  route-volume witness is red when the route of the flight does not pass the
  volume (three of the final five); a
  faced motion between the pair's field and a time-of-flight cone (52.4 to
  67.5 degrees of elevation) is still flown at the unobserved speed of 1 m/s.
- Known after these changes (series r470 to r474, five flights without a
  crash): mean flight speed 2.32 to 2.77 m/s with two flights under the
  2.5 m/s check, and the position estimate check (0.35 m at p95) red in one
  flight of five for ordinary odometry drift.

## v0.3.0 (2026-09-17)

Navigation without GNSS and without a magnetometer: a lidar-inertial
estimator is the vehicle's position and heading, fed to the autopilot as
external odometry, and it is the default of every single-vehicle flight.
The release also carries the resource and transport budgets of roadmap item
10, the withdrawal of the wrong static maps, the braking contract along the
direction of motion and the fixes listed below. Validated on Urban Circuit
Practice 01 (`environment-assets-urban-v1`) with the 3D lidar and no static
map, r430 to r434 on the lidar-inertial profile and r352 to r356 on GNSS.

- Roadmap item 13: the stack flies without GNSS, the magnetometer or the
  simulation heading source, and every single-vehicle flight now does so by
  default. `LOCALIZATION_PROFILE=lidar_inertial` runs a lidar-inertial
  estimator (IMU integration, point-to-plane registration against a sliding
  keyframe submap, a Kalman step with degenerate-axis and innovation gating)
  that feeds the autopilot's external-odometry interface; `gnss` restores
  the simulated GNSS and heading source, which the multi-vehicle missions
  still fly, and `gnss_shadow` runs the estimator beside GNSS for comparison.
  The mission check proves the profile from the autopilot and ROS logs,
  reports the estimator's health and fails a flight that left the autopilot
  without an estimate. Measured at the r430 to r434 series: no crash, 2.57
  to 2.97 m/s, the autopilot's estimate 0.15 to 0.22 m from the true pose
  across the track at p95 against 0.19 to 0.25 on GNSS, the estimator at 0.5
  cores and 59 MiB. Loop closure is deferred: the drift does not grow with
  the flight's length. `docs/localization.md` describes it.
- The static maps published for Urban Circuit Practice 01, Finals Prize Round
  World 07 and Cave Circuit Practice 01 (`static_r050`, `static_r100`) were
  checked against their worlds, found wrong, and withdrawn from the
  environment manifest; the three environments ship their source bundle only
  and fly no-static with the 3D lidar. A release environment may now carry no
  static map, and the topology compiler says so instead of asking for one.
- Every transport hop reports what its delivery took, the mission check
  reads the four hops and splits the observation age, and the obstacle
  memory transports at the scan rate, 10 Hz instead of 2. DDS delivers a
  memory update in 0.15 ms, so the age the planner sees is the publication
  period plus the memory's scan-to-publication time: 404 ms at p50 and 636
  at p95 at 2 Hz against the 600 ms the braking contract charges, 184 to
  200 and 252 to 274 at 10 Hz, for 0.3 cores of the controller and about a
  millisecond of tick. The r352 to r356 series on it flew without a crash at
  2.72 to 3.06 m/s with every dynamics, tick, resource and transport check
  green. Roadmap item 10 closes on that.
- Every flight records what its processes consume (`resources.csv`,
  `resources_host.json`), and the mission check gates the record's coverage
  and the onboard processes' memory growth and reports their cost. On r345
  the onboard processes used 2.73 cores at p50 and 3.36 at p95, 798 MiB of
  resident memory and 206 MiB of GPU memory, the GPU 42 percent of an RTX
  3060 Laptop, at a real-time factor of 1.00; the record cost the flight
  nothing the tick could measure. `docs/resource_budget.md` reads the figures
  and names the Jetson Orin family as the class of onboard computer they do
  not exclude, with every assumption behind that marked as one.
- The rollouts obey the braking contract along their own direction: the
  dynamics carry the contract's admitted speed at 33 vertical shares from
  level flight to a pure climb or descent, read by one lookup in the host and
  CUDA dynamics, the overspeed cost, the reference clamp and the route ETA
  model; the scalar bound is the table's largest entry. One bound for every
  direction was the contract's worst case, 4.62 m/s under the 1.4 m/s^2
  vertical law, and it held the level legs of r312 to r319 at a p90 of 4.3 to
  4.6 m/s against the 5.65 the contract admits there, about a tenth of the
  mean speed. It was flown as `4e1f3fce` and withdrawn after r320, whose
  braking margin the blocked-route distance below had already made negative.
- The blocked-route speed limit measures the distance the vehicle actually
  has to the block: the smaller of the stations remaining along the route and
  the straight line to the blocked sample. A route may turn on its way to the
  block while the braking vehicle crosses the turn's chord, and in r320 the
  block sat 4.8 m along the route with the wall 2.7 m ahead, so the limiter
  admitted 4.36 m/s where the stop it then needed was 2.81 m long and the
  vehicle met the wall a second later.
- Two laws were flown and withdrawn, and what they measured is recorded here.
  A stop whose rest pose released the envelope margin along the clearance
  ladder (so that a stop refused only on that margin, as in r320, is
  published instead of leaving the vehicle without a braking owner) touched
  a wall twice in four flights: r326 at 2.56 m/s and r334 at 0.06 m/s while
  holding. Measured against the true Gazebo pose over 56 hold episodes of
  r303 to r334, a holding vehicle drifts 0.102 m at the median, 0.370 m at
  p95 and 0.394 m at most, which is more than the 0.27 m the envelope
  carries over the hull: the rest margin is not a reserve to release but a
  measured amplitude, and it is if anything too small. The directional
  rollout speed bound was restored on top of that stop and is withdrawn with
  it, since r320 showed it needs the braking owner the refused stop did not
  provide. The tree returns to the state that flew r315 to r319 without a
  crash.
- A leaned execution body (the rim grown to the tilted rim's reach) was flown
  and withdrawn: with it the vehicle never left the launch platform in r325
  (the whole flight in `no_executable_route_hold`, planner p95 4.1 s). The
  measurement that motivated it stands and is recorded here: over the 408
  braking episodes of r303 to r324 the airframe holds 0.303 rad of tilt at
  the median and 0.384 at p95, which puts the rim 0.078 to 0.090 m beyond the
  upright body. It is not what struck the wall in r320: the contact point
  there sits 0.465 m from the true centre, inside the 0.55 m upright body,
  and 0.28 s earlier the footprint readiness already reported
  `strict_status=raw_collision` with `status=clear`, the contact exemption
  covering a body that was still moving into the mapped wall at 1.5 m/s.
- The rollouts obey the braking contract along their own direction: the
  dynamics carry the contract's admitted speed at 33 vertical shares from
  level flight to a pure climb or descent, read by one lookup in the host and
  CUDA dynamics, the overspeed cost, the reference clamp and the route ETA
  model; the scalar bound is the table's largest entry. One bound for every
  direction was the contract's worst case, 4.62 m/s under the 1.4 m/s^2
  vertical law, and it held the level legs of r312 to r319 at a p90 of 4.3 to
  4.6 m/s against the 5.65 the contract admits there, about a tenth of the
  mean speed. Flown first as `4e1f3fce` and withdrawn after r320 struck a wall
  with no braking owner; restored with that hole closed above.
- The production tick takes 22.7 ms at the median and 30.8 ms at p95
  (r314) instead of 52 to 55 and 70 to 98 ms (r303 to r313): a path
  validation builds its collision oracle once instead of once per segment,
  and the oracle's constructor scans every one of the scan's 63 700 lidar
  returns for finiteness (`4b3dac94`). The mission check now bounds the
  tick at 30 ms p50 and 45 ms p95 from the summary percentiles and reports
  the share of ticks over the 20 ms deadline (71 percent on r314).
- The vertical law is checked on the statistic it rests on: the
  descent-arrest check reads the plateau of each arrest episode and holds
  its median over at least three episodes to the law's 1.4 m/s^2; the
  former median over every windowed sample measured the ramps and fell to
  1.16 on r312 against its 1.2 bound while the plateaus sat at 2.0.
- The tracking-error tube law keeps its 0.075 s: the p99 exceedances of
  r288, r307 and r310 were short episodes at horizon rebuilds and 2 m
  radius turns with the position estimate 0.3 m ahead of the vehicle;
  without that lead the p99 is 0.08 to 0.18 m (r312 to r314).
- PX4's EKF2 no longer assumes a 110 ms GNSS delay in simulation
  (`EKF2_GPS_DELAY 0` in the parameter stream). The Gazebo bridge stamps
  the navsat sample at receipt, and the default delay placed the position
  estimate ahead of the true pose along the motion by the speed times
  0.11 s, measured as +0.118 to +0.120 s on r308 and r311 with the
  controller-dynamics recordings, 0.35 m at 3 m/s.
- The vertical law is the fifth percentile of the arrest plateau: the
  guaranteed vertical stopping deceleration and the planned vertical
  acceleration go from 2.0 to 1.4 m/s^2. Over the 91 descent arrests
  recorded in the 25 urban flights r268 to r308 the plateau reaches
  1.41 m/s^2 in 95 percent of them and 2.19 at the median, so half of the
  arrests fell short of the former value, which was the median of five
  flights. The braking contract's worst-direction limit becomes 4.62 m/s
  (was 5.14); the level-flight limit does not move.
- Roadmap: item 12 (persistent full-3D strategic navigation) is closed on the
  v0.2.0 evidence; its unrepeated Manhattan gate, availability targets and
  cooperative/interception re-flights move to item 9, now split into stage A
  (full mission suite on the current locations) and stage B (the large city).
  Item 10 records the debt measured at closure, first of all the production
  tick at p50 55 ms against its 20 ms deadline. Completed items are summarized
  in a Completed section at the end of `docs/roadmap.md` with stable numbers.
- The navigation stack reads the autopilot through one contract
  (`autopilot_state.hpp`, `AutopilotStateSource`); the PX4 adapter
  (`px4_autopilot_adapter.cpp`, the offboard node and the setpoint builders)
  is the only code that includes `px4_msgs`, and a script test pins that
  boundary. The NED-to-map frame, the altitude sign, the heading convention
  and the payload fingerprint live in the adapter alone. The wire is unchanged.
- Every headless flight records the setpoints against the local position and
  the true Gazebo pose, and the mission check holds four controller-dynamics
  measurements to the assumptions of the navigation laws: lateral tracking
  error, descent arrest, position-estimate error and lidar evidence age
  (`scripts/controller_dynamics_evidence.py`, `docs/testing.md`).
- `scripts/prune_sim_logs.sh` deletes simulation logs older than a week
  (`DRONE_GAZEBO_PRUNE_LOGS_DAYS`) from the places the stack writes them:
  every entry of `log/` except `log/tools`, every run directory, and the PX4
  flight logs under `rootfs/<n>/log`. An entry with a `.keep` file on top
  stays; symbolic links and anything outside the repository are never
  touched. The sim wrappers run it before every run; `--dry-run` previews and
  `DRONE_GAZEBO_PRUNE_LOGS=false` disables it. The logs of one month filled
  118 GB before this.
- `stop_sim.sh` stops every container of this repository (the dev image or
  the repository mount) that runs any Makefile `sim-*` target; the former
  pattern named only `sim-gui` and `sim-headless`, so a container left
  behind by `make sim-urban-point-to-point-gui` survived every stop. Stopped
  containers are removed. Every `sim_*.sh` wrapper now runs that cleanup
  before its run and again when the run ends (`scripts/run_sim_wrapped.sh`).

## v0.2.1 (2026-09-14)

- `scripts/bootstrap.sh` prepares a fresh clone with one command: host
  checks, the dev image, the PX4 checkout and its `px4_sitl` build inside the
  container, the workspace build and the urban environment assets, then the
  urban point-to-point simulation (`--headless`, `--no-run`). The 3D-lidar
  profile launches the PX4 binary directly, so the SITL build was a manual,
  undocumented step before. Verified on a fresh clone of v0.2.0: the
  preparation took about 25 minutes with the dev image already present, and
  the headless flight that followed completed the mission at 3.162 m/s
  (389.8 m in 123.3 s) without a crash.

## v0.2.0 (2026-09-14)

First tagged release of the 3D navigation stack: point-to-point flight without
a static map through a complex 3D urban location, from revisioned 3D-lidar
evidence alone. Roadmap items 1 to 8 are complete; item 12 (persistent full-3D
strategic navigation) is the substance of this release and stays in progress.

### Validated scenario

`make sim-urban-point-to-point-headless` on the Urban Circuit Practice 01
location (`environment-assets-urban-v1`), no static map, 3D lidar 360 by 181
beams at 10 Hz. Five consecutive flights on commit `9ab94040` (r288 to r292),
nothing changed between them:

| Flight | Path | Duration | Mean speed | Crash | Route availability | Planner p95 |
|---|---|---|---|---|---|---|
| r288 | 399.9 m | 137.8 s | 2.901 m/s | none | 95.1 % | 154 ms |
| r289 | 384.6 m | 148.8 s | 2.584 m/s | none | 93.1 % | 152 ms |
| r290 | 401.5 m | 134.4 s | 2.986 m/s | none | 92.0 % | 157 ms |
| r291 | 371.5 m | 123.9 s | 2.998 m/s | none | 91.2 % | 154 ms |
| r292 | 417.2 m | 134.7 s | 3.097 m/s | none | 88.9 % | 155 ms |

The mean flight speed counts every hold, stop and replan from mission
readiness to the successful result. The headless mission check requires at
least 2.5 m/s and no crash; it still requires 97 percent route availability,
which these flights do not reach (see the limitations).

Other scenarios (`sim-headless` Manhattan, cooperative traffic, interception)
build and pass their contract tests but were last flown before the September
navigation changes listed below; they are not part of this release's
validation.

### Navigation laws in this release

- Contact is the depth the body already has in the evidence, judged voxel by
  voxel along the departure chain and never carried to another wall; one law
  for the planner and the executor, with a regression reproducing the r216
  contact deadlock (`061e2532`, `4bf8a4dd`).
- A rest hold keeps its anchor while the vehicle still stands within the hold
  tolerance of it, and the offboard continues a lapsed stationary hold at its
  own position (`d746bdb8`).
- A vehicle is at rest only while it is not accelerating: the rest rearm and
  the hold certification require the measured acceleration within 1 m/s^2
  (`ebadf243`).
- The vertical dynamics are the descent arrest the airframe delivers, 2 m/s^2
  for both the guaranteed vertical deceleration and the planned vertical
  acceleration (`a44cc7e0`).
- The tracking-error tube law prices the envelope's clearance with a 0.075 s
  response horizon and a 3 m/s progress floor; the physical body's own
  clearance bounds that floor, down to 1 m/s for leaving a contact
  (`d187e249`, `9ab94040`).
- A blocked route's replacement is taken as soon as it is raw-valid; the
  grace a worse replacement used to earn is nil (`5d5dd9ea`, `cb45e5fb`).
- A full raw snapshot recovers the transport admission from deltas that
  outran it (`b116f7fe`).
- The 3D lidar cloud is registered with per-source time offsets, the position
  source at -120 ms and the attitude source at 0 (`a00368b2`); the memory is
  no longer smeared by the vehicle's own roll and pitch.
- Braking contract: 14 m guaranteed detection range, 2 m physical margin,
  0.6 s evidence age, 4 m/s^2 horizontal and 8 m/s^2 lateral acceleration,
  12 m/s^3 jerk; the translational limit is 5.14 m/s.
- Mean flight speed is a mission-check metric (`03632053`), 2.5 m/s in this
  release.

### Known limitations

- Route availability after bootstrap is 88 to 95 percent on the urban
  location; the 97 percent threshold of the mission check is not met. The
  remaining unavailability is replacement search after walls revealed a few
  metres ahead in unknown space, which stays traversable without penalty by
  design.
- Speed next to walls is bound by the body's own clearance: with the 0.55 m
  body model (0.16 m beyond the rotor tips) and a lateral tracking error of
  0.09 to 0.15 m at p99, the reference falls to 1 m/s where the body keeps
  less than 0.075 m.
- The position estimate is not corrected against the map: PX4's local
  position sits 0.1 to 0.3 m from the true pose, and walls are mapped in the
  estimate's frame at observation time.
- Descents are planned at 2 m/s^2 and arrested at the same; passages that
  open below the vehicle are entered more slowly than before.
- The speed profile, the lidar model and the braking contract are tuned on
  this simulation (PX4 SITL, Gazebo Harmonic, ROS 2 Jazzy). Nothing here is
  validated for real aircraft.

### Compatibility

- Environment assets: `environment-assets-urban-v1` (Urban Circuit Practice
  01), `environment-assets-v1` (Finals Prize Round World 07, Cave Circuit
  Practice 01).
- Runtime: ROS 2 Jazzy, Gazebo Harmonic, PX4 from `external/PX4-Autopilot`,
  the container workflow in `docker/`.
- The runtime manifest of every flight (`log/runs/<id>/manifest.json`) records
  the package version, `git describe`, the commit and the effective overrides.

## v0.1.0

The initial `package.xml` version; never tagged. Roadmap items 1 to 8:
interceptor missions, radar-derived tracking, target prediction, multi-drone
interception, cooperative air traffic, advanced 3D passages and the 3D
perception and raw-world foundation.
