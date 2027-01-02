# Related Work

A review of the open stacks nearest to this one (2026-11-13, by their READMEs
and documentation, not by their code: "not found in the README" is not "not in
the code"), what sets this project apart, where it lags, and what is worth
taking from whom.

## The Nearest Full Stacks

| Project | ROS, autopilot | What it has | Flown for real | Licence |
|---|---|---|---|---|
| Unified Autonomy Stack (NTNU) | ROS 1 and ROS 2 mixed; PX4 or ArduPilot | lidar, radar and IMU SLAM, Voxblox, a graph planner of exploration and inspection, NMPC, a CBF safety filter; smoke, fog and darkness in its paper | mines, tunnels | BSD-3 |
| MRS UAV System (CTU Prague) | ROS 1 stable, ROS 2 Jazzy in transition; PX4 | redundant estimators switched by health, an MPC tracker, a staged failsafe, a safety area | DARPA SubT, MBZIRC | BSD-3 |
| KR Autonomous Flight (UPenn) | ROS 1 | VIO or LIO, a map, planning, control, a state machine | yes | non-commercial research |
| SUPER (HKU MaRS) | ROS 1; PX4 | the ROG-Map and a fast safe planner with a backup trajectory | yes | none |
| CERLAB-UAV-Autonomy (CMU), Agipix (its ROS 2 port) | ROS 1 / ROS 2; PX4 | a map, planning, exploration, a detector of moving obstacles | yes | MIT / unclear |
| Fast-Drone-250 (ZJU) | ROS 1; PX4 v1.11 | VINS-Fusion, EGO-Planner, a 250 mm frame | yes | no commercial use |
| Agilicious (UZH) | ROS 1 | estimation, MPC/INDI, a safety module | yes | academic only |

Frameworks rather than autonomy: Aerostack2, AirStack (CI on a live
simulation), aerial-autonomy-stack (Gazebo Harmonic faster than real time),
px4-ros2-interface-lib (external PX4 modes over uXRCE-DDS). Components:
FAST_LIO, ROG-Map, EGO-Planner, FUEL, GBPlanner, voxblox, MIGHTY.

Tools beside the stacks (read on 2026-11-20, by their pages, not run here):
LidarView (Kitware; Apache-2.0, on ParaView) receives, records and shows
lidar data, reads `.mcap` recordings since 5.0 and subscribes to ROS 2
topics and publishes them since 5.3. A flight's record is opened here by
Lichtblick, which shows the whole flight and not the lidar alone (roadmap
item 42); LidarView was not weighed for it. Kitware's lidar SLAM (LidarSlam,
`gitlab.kitware.com/keu-computervision/slam`; a BSD licence by its authors'
post of 2023-02-17, the README names none) has a ROS 2 wrapper (Humble,
Iron; images for Humble and Jazzy), takes an IMU, GPS and cameras beside the
lidar, and closes loops where it is built with TEASER++ and optimises a pose
graph where it is built with g2o; its README says the loop closure detection
is not yet supported in the ROS 2 wrapper. A candidate reference for the
lidar set's half of roadmap item 41, and since the measurement of
2026-11-26 (the lidar set needs a closure in the held-out worlds:
[localization.md](localization.md)) the second of the three ways named
there, behind a closure of our own over the graph the stereo set has.

Read on 2026-11-28, by their pages, none built or run here:

- **lidar_slam** (`rsasaki0109/lidar_slam`; BSD-2-Clause, its default
  build without GPL parts; C++ with Python entry points; Humble and Jazzy):
  a bag turned into a point-cloud map. The front end is RKO-LIO (MIT), the
  back end `graph_based_slam` on g2o with loop closures by descriptors (Scan
  Context built in; BEV, SOLiD and triangle descriptors; 3D-BBS to verify,
  optional). Shown on Ouster, Livox and Velodyne bags (HILTI 2022, Oxford
  Spires, NCLT, KITTI, GEODE's tunnels, where by its page it did not fail
  and was "not the most accurate"). For this project: a second candidate
  reference for the lidar set's half of roadmap item 41 beside LidarSlam,
  and the nearest reading for the recognition such a closure needs: K93
  found the estimator's own health rule no gate (it accepts 95 to 100
  percent of pairs of different places), and a scan's descriptor verified
  by a registration is the usual answer; its licence allows code to be
  taken.
- **PteroSim** (PteroLabs; proprietary, by its author free for personal,
  academic and non-commercial use, sessions of two hours on the free tier;
  open beta): Unreal Engine 5 with JSBSim's dynamics as a physics and
  rendering backend for PX4 and ArduPilot SITL (the simulator MAVLink API in
  lockstep), a Python API over gRPC; IMU, magnetometer, barometer, GPS and
  a camera, a lidar and a radar "in development" by its author's post; PX4
  lists it as community supported. Not for this project today: no lidar, no
  ROS 2 interface named, and a licence under which the worlds and the
  acceptance could not be published for others to run (roadmap item 57). A
  renderer to remember if photorealistic frames are ever needed for the
  estimator.
- **TFD-SfM** (Chui, Andrade-Loarca, Cremers; arXiv 2505.20858, for WACV
  2027; code "coming soon"): structure from motion over an unordered,
  uncalibrated set of pictures from a cold start, every dense match a 3D
  Gaussian whose variance is optimised with the geometry. Offline (tens of
  thousands of iterations) and built on learned matchers (LoFTR, DKM). Not
  for the vehicle: the estimators here are online, calibrated and without a
  network; a possible offline tool for a map from a recorded flight's
  pictures, which nothing here needs yet.
- **ros2_rust** (rclrs 0.8): roadmap item 56.

Read on 2026-11-22, by their READMEs, neither built here:

- **visloc-rs** (`rsasaki0109/visloc-rs`; MIT or Apache-2.0; Rust, begun in
  2026-05): structure from motion, a stereo-inertial SLAM that is a port of
  Basalt with a keyframe mapper that closes loops, a pose graph,
  localisation against a saved map, and Gaussian splatting from photos and
  360-degree video. No C++, OpenCV or CUDA to build; the GPU through wgpu,
  optional. Places are recognised without a network (VLAD with LSH over
  SIFT or ORB descriptors); learned features are an option. Three ROS 2
  nodes over RustDDS, by its README tested RustDDS to RustDDS and "not yet
  against a ROS 2 install", and "not yet tried on a real robot"; no lidar.
  Its own figures, not a leaderboard's: better than ORB-SLAM3 on 9 of 11
  EuRoC sequences, 0.057 m and 0.072 m on MH_03 and MH_05 with the closure.
  For this project: a candidate third reference for the stereo set's half
  of roadmap item 41 and a reading for its stage 1; an example for item 56.
  Its "street walked with a camera into a simulator" is a splat that
  pictures are rendered from, with no collisions: the sensors here (a
  lidar, a depth pair, time of flight) need geometry, and Gazebo does not
  render splats, so it is not a source of worlds. Read again on 2026-12-06
  (its repository's page; 376 stars): it now names nodes for Nav2 that
  publish `map -> odom`, a mean error of 0.031 m over eleven EuRoC sequences
  on the stereo-inertial set against ORB-SLAM3's 0.035 m (ORB-SLAM3 better on
  MH_04 and MH_05), a localisation against a saved map at 0.019 m, and
  benchmarks on public recordings alone; still no lidar and no robot. Nothing
  changes for this project: the stereo set's estimator and its closures
  exist and are settled by flights (K92); it stays a reference to read ours
  against, and item 56's example of a ROS 2 estimator in Rust.
- **All-St3R SLAM** (KIST and Korea University; arXiv 2610.16143, for IROS
  2026; read on 2026-12-06 by its project page, no code linked there): a
  dense SLAM from one colour camera that leaves moving pixels out of its map,
  on DUSt3R's network with a dense point tracker; about 10 frames a second
  with 7.6 to 9.7 GB of a GPU's memory, 2.3 to 2.5 cm on the dynamic
  sequences of Bonn and TUM. Not for this stack: a network in the place of
  the estimate (roadmap item 50 names the pose estimate as where none is
  proposed), a desktop GPU's memory against R6, one camera with no metric
  scale, and DUSt3R's licence is CC BY-NC-SA 4.0. Its idea is worth keeping
  for item 21's bodies that are not warm: a pixel is moving where what the
  vehicle's own motion predicts for it and what a tracker follows part ways,
  with no class and no segmentation model.
- **GSeg3D** (`dfki-ric/ground_segmentation` and its wrapper
  `ground_segmentation_ros2`; DFKI Robotics Innovation Center; BSD-3; C++
  on PCL and nanoflann; Humble and Jazzy): a lidar scan split into ground
  and the rest on a grid in two passes, coarse and then fine, with an
  optional IMU for the gravity's direction; on the processor alone. Its
  authors' figures on SemanticKITTI: a precision of 96 to 99 percent, a
  recall of 85 to 91, about 48 ms a scan; dense vegetation is its named
  weakness. Not for the vehicle that flies: the memory here is
  three-dimensional and a floor is an obstacle like a wall, and 48 ms is
  most of a planner's tick. A candidate for the support layer of a ground
  platform (roadmap item 60).

Read on 2026-12-06, from Open Robotics' weekly news of 2026-11-30, by their
pages, none built or run here:

- **CIO-LIO** (`Cionix90/cio_lio`; Apache-2.0, a fork of RKO-LIO (MIT) with
  its map on Bonxai (MPL-2.0); C++ and a Python package; Humble, Jazzy,
  Lyrical, Rolling; begun in 2026-06): a lidar-inertial odometry by
  scan-to-map ICP over a voxel map in which every cell models its points as
  a plane or as a gaussian, and answers the registration with a point-to-plane
  or a Mahalanobis term. Each scan's pose covariance comes from the same
  linear system, with the IMU's error over the deskew and a drift term per
  metre, so a corridor's or a tunnel's axis is published as a large
  variance. Its own benchmark (14 streams of Odyssey and Newer College, an
  Ouster on a car and in the hand, one run each, a Core i9-14900K): a median
  drift of 1.92 percent of the path, FAST_LIO's and GLIM's, at 13 ms of a
  processor a scan on two threads against their 28 to 30 ms; a worse aligned
  error (1.28 m against 0.55 and 0.86 m); it diverges on one stream cut to
  16 rings. No loop closure, a start at rest, no vehicle that flies and no
  tunnel among its tests; bit-identical between two offline runs on one
  thread. For this project: the estimator of the lidar set is of the same
  family (scan to map, point to plane, a voxel hash) and goes further on the
  unobserved axis, which it does not only report but carries on the IMU and
  the rotors' drag (K70). Two things it has are worth a measurement here,
  both on a kept bag by replay before any flight: (1) a cell that is a
  gaussian where the surface is no plane, for the cave's rock, where a plane
  fitted to every cell may be what leaves the walls laid twice (K93); (2) a
  published uncertainty that carries the drift per metre, which K95 gave the
  stereo set's sigma and the lidar set's is to be read for. It does not
  answer K93's need (no closure). A candidate reference for the lidar set
  beside FAST-LIO in roadmap item 25's comparisons, and its licence, unlike
  FAST_LIO's GPL, lets code be taken.
- **OpenDroneLab** (`palcode/opendronelab`; AGPL-3.0-only; v0.1.0): one
  container of PX4 v1.17, Jazzy and Gazebo Harmonic, this project's
  versions, in which each flight of a square is scored against Gazebo's
  truth (an aligned RMSE by `evo`) with gates in a file, and OpenVINS runs
  beside EKF2 without being fused. Its figures: 0.257 m with a spread of
  0.002 m over five flights with GNSS against a gate of 0.39 m. The scored
  flight as a regression is roadmap item 46's flight in CI and this
  project's series; nothing new in the method, and AGPL takes no code.
- **Jacob's Ladder** (`CursedRock17/Jacob_Ladder`; a student project, Humble
  with PX4, no licence named in its post): missions written as short Python
  files behind one C++ external mode on px4-ros2-interface-lib, which owns
  arming, takeoff and landing and checks every setpoint before PX4 gets it.
  The shape of roadmap item 44's registration as an external mode, shown in
  SITL; its author's open question (whether one mode is the place to guard
  the setpoints) is the one item 44 answers with a supervisor in a process
  of its own.
- **rmw_unix_socket_cpp** (Apache-2.0; Jazzy, Lyrical, Rolling; 0.6.0) and
  **ros2_shm_sensor_transport**: a middleware for one host on Unix sockets
  with no DDS, and image and cloud payloads in shared memory with their
  headers over DDS. Neither is for this stack: the delivery between its
  nodes is 0.06 to 1.3 ms at the median and is not where the observation's
  age comes from ([resource_budget.md](resource_budget.md)); PX4's bridge
  speaks DDS, which a middleware with no DDS cannot hear; and the second's
  own figure is 0.39 ms against 0.42 ms.
- **NavRl** (`ahmedsleem109/NavRl`; no licence named): a learned layer over
  Nav2 that decides for its own ground robot to go, to yield or to back off
  in a shared corridor, with no server and with lost messages; by its
  author 9 of 10 head-on meetings of four robots in a corridor of 1.1 m
  against 0 of 10 for plain Nav2. The cooperative passage here is decided
  by a referee with rules that can be read (roadmap item 55 asks first
  whether the vehicle should yield at all); a learned policy in that place
  is not proposed.

## The Benchmarks Of Avoidance: AvoidBench And FlightBench

Read whole on 2026-12-07 (roadmap item 57, stage 0), not by their abstracts: AvoidBench (TU Delft; arXiv
2301.07430v1 of 2023-01-18 and the README of `tudelft/AvoidBench`, MIT, last push 2025-03-25; its releases
carry the scenes as a built Unity binary with no licence named) and FlightBench (Tsinghua; arXiv 2406.05687v3
of 2025-05-19, the README of `thu-uav/FlightBench`, GPL-3.0, last push 2025-04-08, and its documentation
page; the scenes and the render binary are downloads with no licence named). Both score a planner that
avoids obstacles and give it the vehicle's true pose; neither flies a whole stack on its own estimate.

| | AvoidBench | FlightBench | This project (roadmap item 57) |
|---|---|---|---|
| Simulator | Flightmare: RotorS dynamics in Gazebo Classic, Unity3D rendering over ZeroMQ; ROS 1 Noetic, Ubuntu 20.04, a GPU with CUDA for the SGM depth | Flightmare with Gazebo 11 dynamics, Unity rendering; ROS 1 Noetic, Ubuntu 20.04, CUDA 11.1 at least; all data over ROS to keep the transport's delay (about 45 ms) | Gazebo Harmonic with PX4 v1.17 SITL in the loop, ROS 2 Jazzy, one container |
| Worlds | Two generated scenes: a forest of 160 by 160 m (trees, bushes, terrain) and a warehouse of textured cylinders; the obstacles placed by Poisson disc sampling, a new map a seed | Five fixed scenes: Forest, Maze, Multi-Waypoint, and two with textures and light (Forest-real, Office-real); ten tests in the paper, eight in the documentation; dynamic obstacles by a Unity script | Four worlds that are places (Urban, a cave, the finals world of DARPA SubT; a coast under the open sky), darkness, smoke, walking bodies |
| The task | Start to goal, both drawn by a seed on opposite edges of the map; 30 maps by 10 or 30 trials; a trial ends at the goal, at a collision (Unity's mesh collider) or at a time limit | Start to goal along a test's fixed points (Multi-Waypoint: several goals in order at different heights); ten runs a test; the expected top speed set to 3 m/s for the methods that take one | A goal in a place of hundreds of metres (Urban 400 m of path), a survey, a return home; five flights a set |
| What the stack is given | Stereo images, the SGM depth of them, the simulator's own depth (not advised), camera info, IMU, the goal, **the true odometry** (`/hummingbird/ground_truth/odometry`) | A depth image (true or SGM; 4 m range, 90 by 75 degrees, 30 Hz), RGB, IMU at 100 Hz, **the true odometry**; the privileged baselines the whole map | The sensors alone: the stereo pair and time of flight, or the 3D lidar; an IMU with the vehicle's imperfections; no GNSS, no true pose |
| What the stack returns | One of four commands to the RPG controller: a pose, a velocity, a reference state, body rates with thrust; and the time each of its iterations took (`/hummingbird/iter_time`) | Body rates with thrust or attitude to a PD controller, or a velocity or a full state to an MPC | Setpoints to PX4's offboard interface over uXRCE-DDS; PX4 flies the vehicle |
| Metrics of a flight | Success rate; path optimality (excess over an A\* path through the truth); energy (the integral of jerk); average goal velocity (the shortest path over the trial's time); mission progress (a projection on the start-goal line); processing time; a contrast factor between two algorithms or between the simulator and reality | Success rate (the goal within 1.5 m with no crash); average speed; computation time (mapping, planning, control); average acceleration, jerk and curvature; progress for the failed runs | No contact (R1); every goal within 2.0 m of the truth at its acknowledgement (R2); the mean speed on the simulation clock (R3, R8); the survey's coverage of the truth (R9) |
| Metrics of a world | Traversability (the mean free path over a grid of points and headings, in vehicle diameters) and the relative gap size | Traversability obstruction (corridor spheres along a guide path), view occlusion (the obstacles in the field of view along it), angle over length (the path's turns) | None: a world is named, not scored |
| Validated on a vehicle | Yes: three maps, twenty trials each, a 6 inch frame with a Jetson Xavier NX, an OAK-D and PX4; the success rate lower than the simulator's at the same traversability | Yes: full pipeline flights and hardware in the loop on a 250 mm frame with an Orin NX and PX4 over MAVLink; the trends keep their order | No |
| Baselines | EGO-Planner, MBPlanner (its gain changed to fly to a goal), Agile-Autonomy (retrained) | Fast-Planner, EGO-Planner, TGK-Planner; Agile, LPA, NPE (learned); SBMT and LMT with the whole map | Its own stack alone |
| Licence | Code MIT; the scenes ship as a built Unity binary with no licence named | Code GPL-3.0, as are five of the six third-party planners it lists; the scenes and the render binary are downloads with no licence named | Code MIT; the worlds' models CC-BY-4.0 and CC0-1.0 (step (a)) |

Beside this project's requirements (R1 to R3, R7 to R9 of the [specification](specification.md)):

- **R1 (no contact).** Both count a collision as the trial's failure and report a rate (FlightBench's best
  ego-vision baseline reaches 0.5 to 0.6 in its hardest tests; AvoidBench's fall with traversability). Here one
  contact fails the acceptance and is repaired. Comparable as it stands: a contact is a contact in all three. What
  differs is the number of trials (ten to thirty a map against five a set) and that theirs is a rate to be
  maximised, not a condition.
- **R2 (the goal in truth).** FlightBench's goal radius is 1.5 m, this project's 2.0 m, AvoidBench's is not
  given in the paper. In both the stack is told where it is: the goal is reached by a vehicle that knows its true
  pose. Here the stack's own estimate says it has arrived and the truth judges it. Not comparable without
  loss: their task measures avoidance and planning alone.
- **R3 and R8 (the mean speed).** FlightBench's average speed is the integral of the true speed over the
  flight's time; AvoidBench's average goal velocity is the shortest free path over the trial's time, which makes
  speeds comparable between maps of different length. This project's mean is the flown path over the time on the
  simulation clock. AvoidBench's form (the shortest path through the truth over the time) is the one that does
  not reward a longer way round, and the truth grids here can give that shortest path.
- **R7 (smoke) and R9 (the survey's coverage).** Neither has a counterpart: no smoke, no darkness, no
  exploration task (MBPlanner, an exploration planner, was turned into a goal seeker for AvoidBench).
- **What neither measures and this project does:** the estimator's error against the truth, the flight without
  GNSS on the stack's own estimate, a loss of a sensor or of the estimator, the return home.
- **What both measure and this project does not:** the difficulty of a world as a number (traversability; view
  occlusion; the turns of a path), the path's optimality against the shortest free path, the smoothness of the
  flight (acceleration, jerk, curvature), the computation time as a reported figure of the benchmark, and a
  flight on a vehicle.

What of this could be taken into the benchmark's tasks and score is proposed in roadmap item 57. No code is
taken from either: FlightBench and five of its six planners are GPL-3.0 ("The Licence Rule" below).

## What Sets This Project Apart

1. A full stack on ROS 2 with PX4 over uXRCE-DDS: nearly every stack that flies
   without GNSS on its own estimation and planning is a ROS 1 one.
2. MPPI on the GPU (and on the CPU and Vulkan) in a flying stack.
3. A persistent incremental 3D planner of the D* Lite kind.
4. Estimator failures, darkness, smoke, the return home without GNSS.
5. Statistical acceptance by series of flights in the simulator.
6. A permissive licence (MIT).

## Where It Lags

- No real flights: every stack above has flown; this one is proven in
  simulation and on recorded data (EuRoC, NTU VIRAL).
- No reviewed publication behind it (roadmap item 58), and no acceptance
  another stack can be flown through (roadmap item 57).
- No radar for smoke (cameras, time of flight, a thermal core).
- No swarm (roadmap item 15).

The honest wording: the most complete open stack of GNSS-denied autonomy on
ROS 2 and PX4, proven in simulation.

## Read On 2026-12-18: Tools, A Patent, A Rule And A Company

Links the owner sent, each read on its own page that day and weighed against
this project; "take" is a proposal, nothing of it is built.

- **Cloudini** (`facontidavide/cloudini`, Apache-2.0; Davide Faconti's):
  compression of point clouds in two stages, an encoding channel by channel
  (X, Y and Z quantised at a chosen resolution, 1 mm by default; integer and
  colour fields lossless) and then LZ4 or ZSTD. By its README it encodes 2.1
  to 2.6 times faster than ZSTD alone on Ouster and Velodyne clouds, and
  about half of a `PointCloud2`'s bytes are padding; it converts an MCAP bag
  without a ROS installation (`cloudini_rosbag_converter`) and measures
  itself on a bag (`mcap_codec_benchmark BAG.mcap --mode V6 --zstd`). It
  bears on what filled the development host's data disk: a lidar flight's
  stack bag is 8 to 40 GB. Measured the same day on one kept bag (r5111, a
  survey of the finals world on the lidar; the converter 1.5.1 at its
  defaults): the 5705 clouds are 96.9 percent of the bag's messages by
  bytes (11.90 GB of 12.27), the encoding takes them to 3.48 GB (0.29), and
  the file, which the recorder already wrote in ZSTD chunks, goes from 4.28
  GB to 2.81, a third less, in 22 s; decoded again in 41 s, 19.5 million
  points of 300 clouds differ from the flight's by 0.5 mm at the most, the
  intensities not at all, and the points without a return stay where they
  were. Not taken: a third of the lidar bags is some 50 GB of the 480 kept,
  the converted cloud is another message type that the stack's replay does
  not read without decoding, and a bag quantised at 1 mm is not the
  flight's input bit for bit, so the replay gate's bags would stay as they
  are in any case. What freed the disk was a rule for what is kept
  ([`tools/README.md`](../tools/README.md)).
- **visloc-rs** again (it is in the nearest stacks above): by its README of
  this day a port of Basalt whose absolute trajectory error is within 0.1
  percent of Basalt's on the eleven EuRoC sequences, 0.031 m at the mean
  against ORB-SLAM3's 0.035, in real time on two x86 cores, with
  localisation in a saved map (3039 of 3040 frames of MH_02 at 1.9 cm) and
  ROS 2 nodes built without a ROS installation; no lidar. Take: a third
  reference beside ours on EuRoC's Vicon room (roadmap items 25 and 41,
  stage 3), and the evidence roadmap item 56 names that an estimator in Rust
  holds its figures.
- **Anneal** (`google/anneal`; BSD-2-Clause, Apache-2.0 or MIT) and
  **Aeneas** (`AeneasVerif/aeneas`, Apache-2.0): formal verification of Rust
  against a specification, proofs checked by Lean 4 (Aeneas also F\*, Coq
  and HOL4). Anneal calls itself alpha and "not yet a trustworthy oracle";
  its default profile covers a pointer-free scalar subset. Aeneas translates
  a subset of safe Rust, without unsafe code or concurrency, and loops in
  part. They bear on the flight supervisor (roadmap item 44, in Rust): what
  either could prove today is a pure function from the supervisor's state
  and inputs to a rung of the ladder, which the unit tests hold now; the
  process itself is timers, messages and a serial link. Not taken; read
  again when one leaves alpha. What costs nothing meanwhile: the ladder's
  decision kept a pure function.
- **XTEND's patent** US 12,832,313, "Methods and Systems for Opening
  Detection and Tracking", to issue on 2026-12-15 (the company's release, as
  DroneXL printed it; the claims were not found that day and are not read):
  doors and windows found in camera images, their corners located for range
  and viewing angle, points tracked and an opening associated between
  frames, the operator picks one and the vehicle is guided through it. This
  stack passes an opening by the free space its memory measured, not by
  finding the opening in a picture, so it is not that method. It bears on
  roadmap items 21 (doors), 50 (recognition) and 59 (the station's picture):
  "the operator points at a door in the picture and the vehicle flies
  through it" is the patent's subject, and its claims are read before any
  such thing is built.
- **ADS-B In and BVLOS.** ADS-B In is the reception of the position reports
  crewed aircraft broadcast (ADS-B Out, 1090 MHz and 978 MHz); BVLOS is
  flight beyond the pilot's line of sight. The FAA's proposed Part 108 (the
  notice of 2025-08-07; the comments on electronic conspicuity and right of
  way opened again on 2026-01-28; no final rule was found published) would
  have an unmanned aircraft yield to an aircraft that broadcasts ADS-B Out
  or an approved alternative, and its detect-and-avoid of everything else is
  the contested part. It bears on the open sky (roadmap items 39 and 53) and
  on item 55: the cooperative avoidance of item 6 already flies on another
  vehicle's intent (position, velocity, predicted path), and a crewed
  aircraft's report is the same message from one that never yields. Take, as
  a proposal for after 1.0: an adapter from such reports to that intent in
  the simulator; the receiver is hardware (item 27).
- **Remote ID (Open Drone ID).** An unmanned aircraft broadcasts its
  identity, position, height, velocity and its operator's place over Wi-Fi
  or Bluetooth; PX4's guide names Japan, the USA and the EU as requiring
  it. Read on 2027-01-01 with the owner's review of a product, Z-SCAN MINI
  (Zing Drone Solutions; a handheld receiver, proprietary, 1000 USD by the
  review, which read the maker's pages and not the article that named it;
  it hears only what broadcasts, and the format is open, with free
  applications and receivers on an ESP32). Opened here: PX4's guide and
  14 CFR 89.310 and 89.320. A receiver is a second source for the adapter
  proposed for ADS-B In above, and a coarse one: the rule asks for at least
  one message a second and a position within 100 feet of the truth at 95
  percent (150 feet for the aircraft's altitude), a GNSS position at that,
  so it warns and does not separate, and says little in a tunnel or a
  building; a vehicle that is not heard stays unknown, which is item 15's
  rule for a silent vehicle. Between the fleet's own vehicles it is not
  needed: their exchange of intent is finer and more frequent. The
  transmitter is hardware (roadmap item 27): PX4 takes a module over
  MAVLink from v1.14 and over DroneCAN on its main branch, marked
  experimental (Cube ID, BlueMark Db201 and Db202mav, Holybro's module;
  ArduRemoteID is the open firmware the last three carry), and
  `COM_ARM_ODID` sets the arming check and the failsafe for a missing one.
  The stack does not change for it: the module talks to the autopilot.
  Nothing is bought and no code is written.
- **SkaiAlly** (skaially.ai; India; proprietary): by its page onboard
  navigation, obstacle avoidance and precision landing, flight without GNSS
  "proven in simulation", a swarm commanded from one station "in
  development", and a flight computer and a battery of its own in build; no
  figure, no code, a test airframe on the bench. The same scope in words and
  the same stage, simulation; nothing to take, and nothing to compare by.
- **ros2-agent-kit** (`fujitatomoya/ros2-agent-kit`, Apache-2.0) and
  **ros2-claude-code-template** (`harunkurtdev/ros2-claude-code-template`,
  Apache-2.0): rules, skills and hooks for agents that write ROS 2 code.
  Nothing to install: the gate, the registers and the goal of
  [`autonomous_development.md`](autonomous_development.md) do here what they
  do, and the template works through sub-agents, which this project's owner
  does not use. One idea to take: the kit's ledger ties a claim "built and
  tested" to the tree it was true of, and this repository's gate flag reads
  `X=0` without the commit (written out in roadmap item 52).
- **ROS News of the week of 2026-12-07**: nothing to act on. Of its items
  the thread on a CPU lidar in Gazebo Harmonic bears on a flight in CI
  without a GPU, and the note on SBOMs for ROS 2 packages on the security
  page; both are written out in roadmap item 46.

## How Products Inspect An Object

What industrial drones and inspection robots do where this project has its
inspection mission (roadmap item 47, [missions.md](missions.md)): how the
object is given, what the operator and the vehicle know of the place, how
the object is found. Compiled on 2026-12-19 from two readings of that day,
the agent's search and the owner's note with its sources; **read it before
the inspection is taken further**. A statement stands on the page linked
beside it, opened that day; one marked "(not opened)" is the note's, its
page refused or was not read, and one marked "(the vendor's)" is marketing
nobody checked. Nothing of it is built here; the last part is proposals.

**In one sentence.** Products almost never recognise the object: it is given
as a place and a coarse geometry (a point, a volume, a route, a few
parameters such as a tower's height), and the vehicle does two things, gets
there and refines its pose against the object on site by lidar or cameras,
sometimes by markers.

### How The Operator Gives The Object

- **A volume, set in the field.** Skydio 3D Scan: "Point at the asset. X10
  does the rest."; the operator sets a scan volume and the drone covers it,
  "without prior knowledge of the structure, including in GPS-denied
  environments", mapping the surfaces as it flies
  ([the product](https://skydio.com/software/3d-scan),
  [the announcement](https://www.skydio.com/blog/introducing-skydio-3d-scan)).
  A telecom tower is a cylinder of four parameters, floor, ceiling, centre
  and radius, flown as a spiral
  ([3D Tower Capture](https://www.skydio.com/blog/announcing-3d-tower-capture)).
  Emesent's Hovermap takes a bounding box and explores it, or a waypoint
  tapped on the live point cloud, also beyond the map it has
  ([Emesent, 2025](https://emesent.com/news/2025/04/29/emesent-enables-fully-autonomous-exploration-and-mapping-of-gps-denied-environments-with-latest-cortex-and-commander-releases);
  the vendor's).
- **A surface marked from beside it.** DJI Pilot 2's slope and facade
  routes: "Fly your drone out press C1 to snap the target surface", then the
  operator trims the surface's border and the route is built from the wanted
  ground sampling distance and the distance to the surface; RTK "must be
  enabled"
  ([DJI](https://enterprise-insights.dji.com/blog/automated-data-capture-for-slope-surfaces-and-building-facades)).
- **A stored route of waypoints**, the commonest: flown once and repeated.
- **Teach and repeat.** DJI's Live Mission Recording: a pilot flies to each
  target once and frames it; on later flights the drone compares its live
  view with the stored reference picture and corrects the framing (AI
  Spot-Check;
  [FlytBase](https://www.flytbase.com/blog/live-mission-recording-and-ai-spot-check-create-once-execute-accurately)).
  Boston Dynamics' Spot is driven by hand with the recording on and repeats
  the walk and its actions
  ([GraphNav](https://dev.bostondynamics.com/docs/concepts/autonomy/graphnav_tech_summary)).
  Flyability's Elios 3 has an "autonomous repeat flight" in its paid tier
  ([a reseller's page](https://mfe-is.com/product/elios-3/); the vendor's).
- **Points picked on a model made before.** DJI Terra generates the
  waypoints from points selected on a 3D model or a point cloud and shows a
  simulated camera view
  ([DJI](https://enterprise-insights.dji.com/blog/dji-terra-updates-faster-data-processing));
  Sharper Shape's planner "automatically creates accurate 3D models of
  powerlines using LiDAR data" and "optimized routes" from them
  ([its service](https://www.automotive-fleet.com/news/automated-drone-inspections-offered-for-electric-utilities)).
  The papers on bridges generate viewpoints from a BIM model, filter them
  for safety and occlusion and order them
  ([ORBIT, ISPRS 2025](https://isprs-archives.copernicus.org/articles/XLVIII-2-W11-2025/25/2025/isprs-archives-XLVIII-2-W11-2025-25-2025.pdf)).
- **In a digital twin.** ANYbotics at BASF: on the plant's CAD model the
  team could "pre-program and simulate the robotic inspection mission", and
  the robot "was able to localize at BASF's real facility using the digital
  twin data" ([ANYbotics](https://www.anybotics.com/?p=2139)).
- **By the asset's parameters.** A patent on wind turbines takes the hub's
  height and the blade tips' radius and builds the frame and the rotor's
  disc from them (not opened).

### What The Operator And The Vehicle Know Of The Place

| | Outdoors | Indoors, underground |
|---|---|---|
| The operator's map | a satellite base map; with mature customers a 3D model from earlier flights | usually none: the map the vehicle builds, shown live |
| The vehicle's map | none (a route, GNSS and local avoidance), or the earlier model | its own, built in flight (SLAM), or recorded at the teaching |
| GNSS | nearly always, often RTK | none |

- **Why RTK outdoors: repeatability.** "When image framing shifts between
  flights, change detection breaks down"; with corrections lost the drone
  "continues safely with a fallback to standard GPS"
  ([Skydio](https://www.skydio.com/blog/rtk-dock-mapping-precise-navigation)).
- **Where GNSS fails outdoors: under structures.** Inspectors of bridges:
  "The GPS loss made us really uneasy"; Skydio flies there on six navigation
  cameras
  ([Skydio](https://www.skydio.com/blog/drones-transform-bridge-inspections)).
- **Without GNSS the map is the product's own.** Elios 3 and ScoutDI's Scout
  137 fly tanks and boilers on lidar SLAM, **piloted**; the live 3D model
  "shows the pilot its location" in dust and darkness, and autonomy is the
  vendors' stated future
  ([xyht](https://xyht.com/aerialuas/built-for-danger),
  [Scout 137](https://measur.ca/pages/learn/continuous-inspection-scoutdi-scout-137)).
  Corvus's warehouse drones fly on cameras alone, "no GPS, no localization
  beacons or stickers on the racks", on a map made at installation and
  updated every flight
  ([IEEE Spectrum](https://spectrum.ieee.org/drone-warehouse-corvus-robotics)).
  Spot's recorded map is a graph of waypoints with a feature snapshot each,
  "locally consistent" with no global frame; it does "not persist across
  reboots", is kept on the tablet and "can be uploaded to and used by other
  robots"
  ([GraphNav](https://dev.bostondynamics.com/docs/concepts/autonomy/graphnav_tech_summary)).

### How The Object Is Found

Mostly it is not: the vehicle comes to the given place and points the
camera at the given angle. Recognition appears where the object moves or
the coordinates do not suffice.

- **Geometry by lidar.** SkySpecs' drone "locates the turbine, flies to the
  top of the tower and identifies the blade positions", with no routine by
  make and model
  ([Vision Systems](https://www.vision-systems.com/embedded/article/16748274/wind-turbine-inspection-drones-utilize-machine-vision-for-consistent-results)).
  DJI's Power Line Follow follows the line its lidar sees, but: "Start the
  task from the transmission tower", the pilot is to "continuously monitor
  the FPV live view" and check that the right line is followed, and it
  "cannot guarantee effective recognition for low-voltage lines"
  ([Zenmuse L2 FAQ](https://enterprise.dji.com/zenmuse-l2/faq)).
- **The pose of a part that moves.** A turbine's blades stop at any angle:
  a system flown over 120 times on ten turbine models takes a prior of the
  hub's position "with considerable error" and a standoff distance, and
  estimates the rotor's plane, the hub's centre and the blades' stop angle
  from a lidar on site
  ([arXiv 2507.04922](https://arxiv.org/html/2507.04922v2)).
- **A network for the parts.** Insulators of a tower inspected in one flight
  with no knowledge of their places or number: given are the tower's largest
  height and width and the GNSS coordinates of it and its neighbours; a
  YOLOv11n finds the insulators in the picture, the lidar's points inside
  the boxes give their place to 0.16 m. One flight takes up to 24 percent
  less time than a scan and then an inspection at eight viewpoints and is
  slower past twenty; the detector's precision fell from 0.81 in simulation
  to 0.17 in the real flight, by fogged lenses and light
  ([arXiv 2602.24011](https://arxiv.org/html/2602.24011v1)).
- **A reading at the inspection point.** ANYmal reads "manometers, square
  and linear gauges, digital and analog counters, LCD displays, and valves";
  the inspection points are set while an operator guides the robot through
  the route ([ANYbotics](https://www.anybotics.com/?p=7719); the vendor's).
- **A picture for the framing, not for the search**: AI Spot-Check above.
- **Defects are found after the flight**, by people or by the vendor's
  analysis of the pictures.

### Tags And Markers

- **Fiducials tie a frame.** Spot needs one "at the beginning of every
  mission (Autowalk only)": AprilTag Tag36h11, "146mm square"; without one
  it can take an initial guess or match the local geometry to the recording
  ([initialization](https://dev.bostondynamics.com/docs/concepts/autonomy/initialization)).
  Docks use a landing marker for the last metres (not opened).
- **Barcodes and RFID identify the goods, not the place.** Gather AI's
  drones scan "barcodes, lot codes, expiration dates and box counts"
  ([TechTarget](https://www.techtarget.com/searchenterpriseai/feature/Autonomous-warehouse-drones-streamline-inventory-control));
  Verity's with Maersk read RFID "with over 99.9% accuracy" at up to "1,000
  tags/items per second", an estimate of the product's speed
  ([ISA](https://www.isa.org/web/acom/article/verity-on-maersk-rfid-tech-autonomous-drones));
  an oil field's tagged pipes got their place from the drone's GNSS
  ([RFID Journal](https://www.rfidjournal.com/?p=68570)).
- Outdoors (towers, bridges, masts) tags are hardly used: the objects are
  large and have coordinates. No product read here finds the object of an
  inspection by a tag.

### What Else The Products Answer

- **The result is data comparable over time**, not an arrival: the same
  frame every time. It is what the industry values most.
- **Who sees that the inspection is whole:** the operator, on site. Skydio
  shows the surfaces already photographed over the live picture (AR
  Coverage) and a simplified model right after the flight; the full model is
  built after it by other software
  ([the announcement](https://www.skydio.com/blog/introducing-skydio-3d-scan)).
- **One flight or two.** The classic is two, a coarse model and then the
  close pictures; the research above moves to one.
- **The vehicle is kept inside the scan's volume** and enters and leaves it
  at one place (Skydio's visual geofence; not opened).
- **A person watches** even the automatic modes (DJI's line following).
- **Without a link**: Hovermap flies on beyond its radio's range and
  returns (the vendor's); Elios 3 has a return to home.

### What It Means For The Inspection Here (Proposals)

The mission as built: a box in the map frame and a distance, the box grown
by the distance surveyed first, viewpoints on the normals of the measured
surface, a frame logged at each, no network and no model's name (F25, R11,
K110).

1. **The box and the distance stay.** A volume given by the operator and
   covered by the vehicle is the industry's own interface where no model
   exists, and "where roughly, what shape, refine on site" is its common
   pattern; the survey of the grown box is that refinement.
2. **The project's place is the segment the products fly by hand.** Under a
   bridge, inside, underground: there the products are piloted on a live map
   or teach and repeat. An inspection flown by order alone, without GNSS, is
   rare.
3. **Repeat a taught inspection.** The frames of a first flight (their poses
   and headings, `INSPECTION_FRAME`) as the order of the next, on the saved
   map (K71), so that two inspections are compared frame by frame. What RTK
   gives the products outdoors, relocalisation and the loop closures give
   here (K57, K92, K107); how near a frame is repeated is the figure to
   measure first.
4. **A reference picture closes the framing.** The stored frame matched to
   the live one at the viewpoint, as AI Spot-Check does; the stereo set
   already keeps features of its keyframes (K92).
5. **Shapes that are not a box.** A cylinder of four parameters for a mast,
   a column or a tank; a surface picked from beside it, as DJI's facade.
6. **A fiducial at the start** ties the vehicle's frame to the customer's
   coordinates, so that a box means the same on every flight and to the
   operator. It is a measurement, not knowledge of the place (I5 holds); on
   a real site without one, a box "in the map frame" has no meaning to the
   operator. The owner's to decide.
7. **Coverage shown to the operator while the vehicle flies**, by the
   memory and not by the truth: item 59's station; `tools/inspection_coverage.py`
   reads it after the flight against the truth.
8. **The scan's volume as a fence**, entered and left at one place: beside
   item 44's safety area.
9. **A network is nobody's interface for the object.** It appears for the
   parts of one class of asset flown in numbers and for readings, and loses
   most of its precision from simulation to a real flight; here it stays a
   hint (item 50), proposed, and added only on the owner's word.

## How Products Follow A Moving Object

What drones do where this project has "the following of a target" on its
roadmap (item 47, not begun): police programmes that answer a call with a
drone, the trackers of Skydio and DJI, the consumer "follow me", the standard
messages and the research. Compiled on 2026-12-19 from two readings of that
day, the agent's search and the owner's note with its sources; **read it
before the following is designed**. A statement stands on the page linked
beside it, opened that day; "(the search's reading)" marks one read through
a search's summary, "(not opened)" one of the note's whose page refused, and
"(the vendor's)" one that is marketing nobody checked. Nothing of it is
built here; the last part is proposals.

**In one sentence.** Following is a person and an automaton together: a
dispatcher or a sensor gives the place, a person picks the target in the
picture, and the automaton keeps it in view and keeps beside it, falling
back on a prediction or on the target's own signal when it loses sight; in
the open air, on GNSS, above what it could hit. No product pursues a target
nobody pointed at, and none follows one through a building without GNSS.

### How The Operator Gives The Target

- **A place, from a call or a sensor.** The police "drone as first
  responder", begun at Chula Vista in October 2018 with a teleoperator
  "operating remotely from within the police department"
  ([Police1](https://www.police1.com/drones/dfr-in-action-inside-chula-vista-pds-drone-as-first-responder-program?p=4)):
  the operator launches "to incidents with one click on a map populated with
  calls for service from your Computer-Aided Dispatch (CAD)", docked drones
  "ready to fly within 20 seconds"
  ([Skydio](https://www.skydio.com/solutions/dfr/how-dfr-works); the
  vendor's). Flock's docks answer the "geo-coordinates of 911 calls, LPR
  hits, gunshot detection"
  ([Flock](https://www.flocksafety.com/products/flock-aerodome-drone-as-automated-security)).
  The drone arrives at a place, not at a target.
- **A description, read by a person.** "A car of this make, this plate":
  Skydio's telephoto camera shows "critical details from more than 800 ft
  away" to tell whether a vehicle matches a description
  ([Skydio](https://www.skydio.com/blog/images-skydio-x10-redefining-patrol-led-deployments));
  Flock runs a plate read from the air against the agency's hot lists and
  tells the operator of a hit (the search's reading). The description finds
  the car; a person decides to follow it.
- **The target itself, marked in the picture.** DJI's SDK takes the target
  as a rectangle of the picture, `setTargetRect`, "normalized to [0,1]", or
  as a point round which the vision "recognizes the object", or as one of
  the subjects the aircraft sensed by itself
  ([DJI Mobile SDK](https://developer.dji.com/api-reference/android-api/Components/Missions/DJIActiveTrackMission.html)).
  Flock: "With a single click, the drone and camera will autonomously follow
  a vehicle"
  ([Flock](https://www.flocksafety.com/blog/flock-aerodome-software-updates-fall--2025);
  the vendor's).
- **The standard has the messages.** MAVLink's camera protocol:
  `MAV_CMD_CAMERA_TRACK_POINT`, `MAV_CMD_CAMERA_TRACK_RECTANGLE` and
  `MAV_CMD_CAMERA_STOP_TRACKING` start and stop a track on a point or a box
  of the picture; `CAMERA_TRACKING_IMAGE_STATUS` reports the tracked thing in
  the picture and `CAMERA_TRACKING_GEO_STATUS` "the target's location in
  physical coordinates"; three capability flags say what a camera can
  ([MAVLink](https://mavlink.io/en/services/camera.html)). All of the common
  set, no dialect.

### What The Operator And The Vehicle Know Of The Place

- **The operator has the city's map** with the calls, the officers and the
  drone on it, and the live picture; no 3D model is needed. The video goes
  "to officers, supervisors, dispatchers, and command staff" (Chula Vista).
- **The vehicle has no map; the trick is to fly above everything.** Flock:
  "Fly at 200 or 400 feet". DJI's advice for a follow: "maintain a flight
  altitude higher than surrounding obstacles" and "whenever possible, fly in
  open spaces"
  ([DroneDJ](https://dronedj.com/dji-drone-follow-tracking-how/)). Lower
  down the local avoidance works and the follow gives way to it: DJI's
  Trace follows "while avoiding obstacles"; Skydio's follow may stop and
  hover at a possible obstacle while it keeps the target in the picture (not
  opened); and "hard to see objects like power lines can be missed" (the
  search's reading).
- **GNSS is taken for granted outdoors**, and the follow itself is relative:
  the drone keeps a distance and an angle to the target by its camera, and
  the global position serves to give the target's coordinates to the people
  on the ground and to come home. PX4's Follow-Me, which follows by
  positions alone, says of itself: it "does not implement any type of
  obstacle avoidance", is for "wide-open areas", follows by default 8 m
  behind and 8 m up, and a bias of 3 to 5 m between the two receivers can
  make it follow a "ghost target"
  ([PX4](https://docs.px4.io/main/en/flight_modes_mc/follow_me)).
- **The flight is beyond the pilot's sight, under waivers**: over a thousand
  agencies held them by February 2026 (EFF; the search's reading).

### How The Target Is Held

- **A trained detector of a few classes.** DJI's Matrice 4 carries "a
  built-in model for detecting vehicles, vessels, and subjects" and
  "supports switching to other models"
  ([DJI](https://enterprise-insights.dji.com/blog/top-features-of-the-matrice-4-series)).
  No product read here tells a person or a car by anything else.
- **A tracker of the one picked, with a prediction.** DJI's Smart Track
  "continuously adjusts by predicting the subject's speed and reappearing
  position"
  ([DroneXL's review](https://dronexl.co/2025/02/07/dji-matrice-4t-review/));
  Skydio's "predicts subject movement by analyzing speed, direction, and
  visual appearance" and reacquires a subject "briefly hidden behind
  obstacles", in colour or thermal (the search's reading); Flock's will
  "predict paths when vehicles go behind buildings or trees" (the vendor's).
- **Two things are called following.** The camera holds the target while the
  drone stands: in that review the drone "hovers in one place, rotating and
  zooming to create the illusion of following the subject". Or the drone
  moves: DJI's Trace "follows the subject from behind or from a constant
  angle", Parallel "flies alongside the subject at a constant angle and
  distance", Spotlight leaves the flying to the pilot; Flock's follow
  matches the vehicle's speed and direction and trails behind it for the
  plate.
- **Losing the target is the trade's main trouble.** "Occlusions caused by
  buildings, trees, and other obstacles occur frequently", partial or long
  ([a survey](https://www.techscience.com/cmc/v88n1/67335/html)); the
  trackers assume a linear motion through them. The lock itself errs: DJI's
  consumer tracker took a cyclist for a pedestrian and lost him when he sped
  up (the search's reading), and Skydio shows a warning when its lock may
  have passed to another person (not opened). A fast car is hard: "it can be
  challenging when subjects, like cars, pass by quickly" (the review).
- **A person holds it when the tracker does not.** San Francisco, 1 December
  2026: a plate reader flagged a stolen car, the patrol units "terminated
  the ground pursuit", the drone unit kept watching the car to where it
  parked, and a second operator's drone followed the passenger on foot;
  whether any of it was automatic the report does not say
  ([DroneXL](https://dronexl.co/2026/12/12/sfpd-drone-pursuit-stolen-car-alpr-skydio-video/)).

### Tags And Signals: What Makes A Follow Reliable

- **A beacon on the target.** Skydio's Beacon adds a follow by GNSS: the
  drone goes on when it loses sight of the target and takes it up by sight
  again (not opened; "it can even follow you when the cameras can't see
  you", the search's reading).
- **A phone as the beacon.** The first drones followed the transmitter in
  the controller alone: accurate, and they "lacked obstacle avoidance"
  (DroneDJ). PX4's Follow-Me is that: the target broadcasts its position in
  MAVLink's `FOLLOW_TARGET`.
- **A dart on a car.** StarChase: a launcher in the patrol car's grille
  sticks a tag on the fleeing car, which "transmits vehicle location updates
  every 2-5 seconds"; a tagged driver "slowed to within 10 miles of the
  posted speed limit in less than 2 minutes", and 80 percent were
  apprehended
  ([NIJ](https://nij.ojp.gov/index%2Ephp/library/publications/pursuit-management-fleeing-vehicle-tagging-and-tracking-technology)).
- A tag takes away the question of telling the target again.

### What Else The Products Answer

- **From how far.** From far and above, by the optics: "closely monitor and
  track individuals or situations from a safe distance" (Skydio); BRINC's
  Guardian lists "640x Total zoom"
  ([BRINC](https://brincdrones.com/guardian/); the vendor's).
- **Whether the drone keeps up with a car.** "Many cannot keep up with a
  moving vehicle, especially over longer distances"; Guardian, of 2026, is
  sold as the "First Drone That Can Pursue Vehicles", "62 Minutes of Flight
  Time" and "60 mph Top Speed"; the aim is to keep the suspect in view "
  without risking any lives", not to stop the car
  ([DroneLife](https://dronelife.com/2026/04/29/police-drone-vehicle-pursuit-brinc-guardian/)).
- **When the link is lost.** Skydio follows on for 30 s, then comes home,
  or goes to the target's last place if no home is set (not opened). For
  the link itself: a satellite connection (BRINC), "four independent
  cellular modems and 15 antennas" (Flock).
- **When the battery ends.** Another drone takes over: "on-station relief",
  one drone covering the scene while its relief is launched, with people
  "supervising more than one aircraft" and not flying each
  ([Skydio](https://www.skydio.com/blog/multi-drone-operations-dfr)); Flock
  lets one pilot hold "up to four drones at once" with a waiver.
- **Where the person is.** In the loop, always: the automaton takes the
  flying, the choice of the target and every decision stay a person's.
- **Whether it is allowed.** The limits are part of the product. Illinois's
  act on first-responder drones prohibits "the use of facial recognition
  software on drones" and has what they gather destroyed "within 30 days"
  ([Route Fifty](https://www.route-fifty.com/emerging-tech/2023/08/policing-police-drones-how-regulations-can-protect-privacy-while-expanding-public-safety/389403/));
  Washington's police may not "track or identify specific individuals who
  are participating in First Amendment assemblies"
  ([MPD](https://mpdc.dc.gov/node/1731036)). EFF warns of drones as flying
  plate readers that "make it easier than ever for law enforcement to
  follow you" (the search's reading); the police answer that a drone ends a
  dangerous chase.

### What The Research Adds

The planners that follow a target through obstacles are a line of their own
(the Zhejiang FAST lab's): Fast-Tracker predicts the target's motion from
its observations and searches a path informed by it; Elastic-Tracker takes
the target from an object detector, predicts it with no model of its
intent, and optimises safety together with visibility by an analytical cost
of occlusion ([arXiv 2109.07111](https://arxiv.org/abs/2109.07111));
Eva-Tracker adds a path made to see the target again once it is lost (the
search's reading). The newest work asks a network where an unseen target
may be: CosFly-VLA grounds the target, estimates whether it is visible and
gives the flight's actions, against policies that "lose the target during
sustained occlusion" and fly to the wrong place; not flown on a vehicle
([arXiv 2607.15004](https://arxiv.org/abs/2607.15004)). None is a product;
all assume the detector.

### What It Means For A Following Here (Proposals)

1. **The products' following is not this project's place.** Theirs is high,
   in the open, on GNSS, where the obstacle memory and the planner have
   nothing to do. What nobody sells is the following of a person through a
   building or underground without GNSS: there the memory, the planner and
   the stopping laws are the whole of it.
2. **Without GNSS the follow itself is possible, the report of the target's
   place is not.** Keeping the target in view is relative, by the camera;
   giving its coordinates to anybody needs a frame they share, the question
   of item 15's shared frame and of the fiducial proposed for the
   inspection.
3. **The operator marks the target and watches; the vehicle does not search
   by a description.** The interface is the standard's: the camera
   protocol's track commands and statuses through the flight supervisor, as
   every other command (item 59, stage 0: the common set, no dialect). It
   needs the station's picture (item 59, stage 3).
4. **A target that reports itself is the cheap and honest first step.** A
   person carrying a transmitter (`FOLLOW_TARGET`, a beacon) is followed
   with no perception at all; it proves the continuous objective before any
   detector exists, and it is the use nobody disputes: one's own object,
   the filming of a person, the escort of a rescuer.
5. **What sees the target without a network.** The products all use a
   trained detector. What this stack has in its place: the thermal core's
   warm body and the moving layer's track of it (items 21 and 32; K64 to
   K66, K87), the lidar's clusters of moving points, a beacon. A class in a
   picture, "the red car", is item 50's network, proposed to the owner and
   added only on the owner's word.
6. **The stack's parts fall on the mission.** The MPPI takes a cost of
   keeping the target in view at a distance; the persistent planner flies to
   the last place the target was seen; the survey's frontiers are the search
   for it; the failsafe ladder (K90) is what happens when the link is lost.
7. **The planner needs a continuous objective**: a goal that is a sample of
   the target's follow point, a route that ends without a stop, a replan as
   the target moves.
8. **Visibility is a cost of its own.** A route that keeps the distance and
   loses the sight is no following; the research's occlusion cost is the
   thing to read.
9. **The lost target has a law.** Predict from the last speed and direction,
   go where the target would be, look, and say so to the operator; no latch
   and no place closed by it (I3).
10. **A standoff is owed.** Today a warm body is something the vehicle stops
    for and turns to; a following keeps near one on purpose. The distance,
    the height and what happens when the person turns round are to be
    decided before any flight (item 55, the vehicle yields).
11. **What the project says of the use is the owner's.** Following people
    who did not ask for it is surveillance wherever it is flown, and the
    law treats it so; the documents call the stack a simulation and name no
    use.

## How Products Count A Warehouse's Stock

What drones do in a warehouse where a person with a scanner and a lift
counted before: they fly the aisles, read the labels on the pallets and
tell the warehouse's records where the two disagree. The owner's idea of
2026-12-19 for a mission here ("an inspector of a warehouse's stock that
flies between the racks and scans the codes"). Compiled on 2026-12-19 from
two readings of that day, the agent's search and the owner's note with its
sources; **read it before roadmap item 65 is begun**. A statement stands
on the page linked beside it, opened that day; "(the search's reading)"
marks one read through a search's summary, "(the vendor's)" one that is
marketing nobody checked, and "(not opened)" one of the note's whose page
refused. Nothing of it is built here; the last part is proposals.

**In one sentence.** A stock count by drone is a patrol of rack faces
without GNSS, in aisles a metre and a half wide, mostly at night with no
people about, whose product is not the flight but a short list of places
where the picture and the warehouse's records differ; the flying is sold
as needing nothing installed, the reading is of the labels that are
already there, and what the drone cannot see from the aisle it does not
count.

### Who Sells It And What They Fly

- **Corvus Robotics** (Corvus One). A drone of its own with 14 cameras,
  "only cameras and neural networks", no beacon, reflector, sticker or
  Wi-Fi for its position; it works with the lights on or off and beside
  the people at work; a dock at the end of a rack charges it and takes its
  data
  ([MIT News](https://news.mit.edu/2024/corvus-autonomous-drones-precisely-track-warehouse-inventories-1220)).
  Its stack is visual-inertial SLAM, a dense volumetric map and motion
  planning on board, on ROS with PX4 for the flight control; 200 to 400
  pallet positions an hour a drone, the recharge counted in
  ([IEEE Spectrum](https://spectrum.ieee.org/drone-warehouse-corvus-robotics)).
  More than 300 devices in 26 states of the USA, Canada and Mexico, "over
  a million locations every month"; one customer flies more than 40
  drones in nine centres; 20 million dollars raised in August 2026, 38 in
  all, its technical founder now its head
  ([Robotics 24/7](https://www.robotics247.com/article/corvus-robotics-announces-20m-in-new-funding)).
- **Gather AI.** Bought drones, not its own: DJI's first, and since 2025
  ModalAI's Starling 2 Logis beside them, "powered by ModalAI's VOXL 2
  autopilot", which flies aisles 4 feet 5 inches wide where the DJI needs
  5 feet 4; 900 pallets an hour before and 1 500 with it, 99.9 percent
  accuracy (the vendor's;
  [ModalAI](https://www.modalai.com/pages/gather-ai)). A person starts and
  ends each mission and the drone flies the aisle by itself, nobody at a
  stick
  ([Modern Materials Handling, Barrett](https://www.mmh.com/article/automation_where_it_counts_at_barrett)).
  A battery changed by a machine: "within three minutes, you're up and
  flying"; and cameras on lift trucks that read each pallet as it is moved
  ([Supply Chain Management Review](https://www.scmr.com/article/from-scan-events-to-continuous-visibility)).
  It bought the assets of its rival Ware (the search's reading) and raised
  40 million dollars in February 2026, 74 in all
  ([DroneLife](https://dronelife.com/?p=108801)).
- **Verity.** A system of drones and chargers, begun with IKEA in 2020:
  more than 100 drones in 16 of its sites by 2023
  ([Popular Science](https://www.popsci.com/technology/ikea-drone-warehouse/)),
  250 in 73 by a later count (the search's reading); more than 100
  warehouses and millions of unattended checks a month (the vendor's;
  [ISA](https://www.isa.org/web/acom/article/verity-on-maersk-rfid-tech-autonomous-drones)).
  What the site gives it: power for the chargers and a network at the
  chargers, "which mostly is just Wi Fi"; two drones in a small site,
  "more than 10 of them, but always less than 20" over a million square
  feet
  ([JLL, D'Andrea](https://www.jll.com/en-us/podcasts/podcast-how-drone-tech-is-changing-warehouse-management)).
  The note's award of 2026 and half a million pictures a day are not
  opened (the page refused).
- **A person flying a bought drone.** Aeriu's customers fly a DJI Mavic 2
  Pro by hand, in the slow mode, the work area closed to everybody else,
  and a cloud service reads the pictures
  ([DJI](https://enterprise-insights.dji.com/blog/drone-barcode-warehousing-with-aeriu)).
  PINC's customer who flew by hand "crashed"
  ([Modern Materials Handling](https://www.mmh.com/article/warehouse_drones_ready_for_digital_inventory_management)).
- **A drone on a ground robot.** The ground vehicle navigates and carries
  the battery, the drone only rises along the rack. Cypher Robotics'
  drone is "tethered to the inside of the AMR platform" and "can operate
  for up to five hours" (the vendor's;
  [TechCrunch, by Yahoo](https://finance.yahoo.com/news/cypher-inventory-drone-launches-autonomous-214213808.html)).
  doks. innovation's inventAIRy XL, out of Fraunhofer IML's InventAIRy
  project of 2014: "in excess of 2000 rack locations per autonomous
  mission" (the vendor's; the search's reading; the note's pages on it
  refused). Hardis's EyeSee flies a flight plan set beforehand, by an
  indoor positioning of its own
  ([Logistics Matters](https://www.logisticsmatters.co.uk/?p=16288)); that
  it rides a ground robot to 14 m is the note's, not opened.
- **No drone at all.** Dexory's ground robot raises its cameras "up to
  14m" and reads a whole rack in one pass of the aisle, more than 10 000
  locations an hour; a round of 100 million dollars in October 2025
  brought its funding to 165
  ([Modern Materials Handling](https://www.mmh.com/article/dexory_closes_100_million_funding_round)).
  It says of drones what a rival would: short flights, aisles closed,
  crashes, clearances (the vendor's;
  [Dexory](https://hub.dexory.com/inventory-drones-alternative)). Vimaan
  began with drones and moved to cameras on lift trucks and at the doors
  ([Modern Materials Handling](https://www.mmh.com/article/eyeing_vision_for_inventory_improvements/Gather_AI)),
  and argues the case against them: a battery "cannot last longer than 20
  minutes", a view not "much larger than one foot", an aisle 300 feet long
  and 30 high scanned in "over five hours", eight to ten drones and three
  or four people to keep a count going, the aisle cleared first, a payback
  "of 18 to 24 months if one is lucky" (a rival's;
  [Vimaan](https://vimaan.ai/why-warehouse-drones-are-a-bad-idea-webinar)).

### How The Count Is Ordered And What Comes Back

- **Ordered by a calendar or by a place, not by a pilot.** Corvus's
  customers set no-fly zones, flight behaviours and a schedule (MIT News);
  its software is like a calendar's, and a spot check of named places can
  be asked for (Modern Materials Handling). At GNC the schedule is set
  with Corvus and moves round the picking
  ([DroneXL](https://dronexl.co/2026/06/27/corvus-robotics-drones-gnc-98-day/)).
  Gather AI's mission is a section of an aisle set beforehand, typically
  every licence plate of ten full bays, in a site of 34 aisles of 26 bays
  and 10 levels (Barrett). Verity's managers schedule the flights and
  close an area to them, an aisle under repair for one
  ([RFID Journal](https://www.rfidjournal.com/?p=222830)).
- **The operator's map is the warehouse's addresses, not a geometry.** An
  aisle, a bay, a level; the drone ties the two: EyeSee "automatically
  translates its 3D position into a logistics address (storage location)"
  (Logistics Matters).
- **The warehouse's system is the record; the drone brings exceptions.**
  The scan goes to the customer's warehouse management system, the record
  of what is where, and each difference comes sorted by kind with a
  resolution suggested (MIT News). Corvus works with such a system or
  without one, a file exported where there is none
  ([MHL News](https://mhlnews.com/new-products/product/55234443/autonomous-inventory-management-system)).
  What the people get is "a concise list of items to verify rather than
  randomly going out and starting to count"
  ([TechTarget](https://www.techtarget.com/searchenterpriseai/feature/Autonomous-warehouse-drones-streamline-inventory-control)).
- **A person still looks, and the drone is sometimes the one that is
  right.** A blurred picture is zoomed until the plate reads (Barrett);
  IKEA's staff review what the drones bring (Popular Science). At GNC one
  or two people verify the drones' data and some 2 percent of the reports
  are audited; a drone reported 600 boxes where the system held 60, and
  the system was wrong, a zero dropped at the keyboard. A difference shows
  the next time a drone passes the aisle, usually within hours (DroneXL).
- **What the numbers are.** A warehouse counted once a quarter carries
  "error rates of four to five percent"; counted nightly, "close to zero"
  (D'Andrea, JLL). Twice a year becomes once a week or more (MIT News);
  one pass that took a counter two months becomes 52 a year (TechTarget);
  quarterly audits become monthly and the orders not shipped fall from
  several hundred a day to some 98 (DroneXL). 1 200 places a day with one
  operator against 800 with four counters (TechTarget); "$1.50 per scan"
  by hand against "10 to 20 cents" (Barrett).

### What Is Read

- **The labels that are already there.** The pallet's licence plate (a
  barcode), the rack's location label, text beside them: PINC reads
  printed text, barcodes and handwriting, and learns how the site labels
  its stock; "drone-based technology has to work within existing
  infrastructure and labeling practices" (Modern Materials Handling; the
  search's reading of the quotation). Corvus reads "any barcode symbology
  in any orientation" on the front of a carton or a pallet (MHL News);
  where a pallet carries several labels EyeSee takes the one the count
  needs (Logistics Matters). Gather AI reads barcodes, text, lot codes,
  expiry dates and counts of cases, and the empty place (Modern Materials
  Handling).
- **Mostly not a QR code.** A pallet's standard number, the SSCC, "can
  only be shown in a GS1-128 barcode", a one-dimensional one, its bars
  from 0.495 to 0.94 mm wide and at least 31.75 mm high (GS1's guides; the
  search's reading). A QR code or a DataMatrix is the exception, where the
  site prints one.
- **By pictures first, decoded after.** The drones photograph and a
  service reads: in the cloud at Verity and Aeriu, with more than "10 data
  points with every image" at Gather AI. Nobody describes a scanner's
  laser on a drone; Corvus's patent of 2016 names a camera with a global
  shutter, against the blur
  ([US 11164149](https://patents.google.com/patent/US11164149)).
- **Only what faces the aisle.** The stock has to stand before the drone;
  an analyst doubts the count for that reason, the drone seeing the front
  of a pallet and no more (Modern Materials Handling). Forward picking
  areas are not flown, the codes there being out of sight, and the site
  keeps its labels in one place on every pallet and lets no pallet
  overhang (Barrett). Cases opened for picking are not counted; the wrap
  round a pallet is read through (DroneXL). Depth pictures are sold for
  "double deep racking" (ModalAI), and a count of the cases on a pallet
  inferred from its history
  ([FreightWaves](https://freightwaves.com/?p=507411)).
- **Radio where sight ends.** Verity added an RFID reader for "inventory
  beyond line of sight", "inside and beyond boxes": 1 500 flights, 80
  million reads of 1.25 million tags, each tag given a place (ISA), at
  less than a tenth more power (RFID Journal). MIT's RFly of 2017 has the
  drone relay an ordinary reader's signal and places a tag within 19 cm
  ([MIT Media Lab](https://www.media.mit.edu/articles/drones-relay-rfid-signals-for-inventory-control/)).
  Fraunhofer's first InventAIRy drone carried an RFID reader beside two
  cameras and a 3D lidar
  ([Beul et al.](https://arxiv.org/abs/1809.06628)).

### How The Drone Knows Where It Is

- **No satellite, and a place that repeats itself.** Walls, ceilings and
  shelves look alike and the stock changes all the time; "being able to do
  place recognition at the granularity that we need while everything is
  changing is really hard" (Corvus's CTO, IEEE Spectrum). The research
  says the same: no GNSS, layouts symmetric and repeating, and at height a
  small error of attitude is a large one of position
  ([Chaffilla et al.](https://www.mdpi.com/2504-446X/9/11/792)).
- **A map made once, kept by the flights.** Corvus installs docks and
  measures the place roughly with tape, and the drones fill in the rest
  (MIT News); one map of the operating area, of geometry and of meaning,
  updated on every flight, with the building's structure and things that
  seldom move taken into the SLAM for its loop closures (IEEE Spectrum).
  Verity maps on site to confirm "the drones can fly everywhere where
  they're supposed to fly" (JLL). A site is set up in a week (both).
- **Nothing stuck on the racks, as a selling point of the three.** The
  markers in Corvus's own video are its test hall's, for the truth to
  compare with (IEEE Spectrum). It was not always so: the same company's
  patent of 2016 puts identifiers at the ends of the aisles and at
  reference points up the racks for the levels, beside a positioning system
  of beacons, lidar or camera SLAM (US 11164149).
- **What the others lean on.** A review of 118 studies lists the choices
  for a place without GNSS as "UWB/VIO/SLAM/marker-based localization"
  ([Drones, 2026](https://www.mdpi.com/2504-446X/10/3/189)). The floor's
  grid that a warehouse paints for its ground vehicles, followed by one
  cheap camera ([arXiv 1906.01299](https://arxiv.org/abs/1906.01299)). The
  codes themselves: WareVision corrects the drone's position by the
  barcodes it has read (the search's reading). A ground robot localized on
  a floor plan with the drone held over it by ArUco markers (Chaffilla et
  al.).
- **Lidar was the first answer, cameras the sold one.** Fraunhofer's drone
  ran SLAM on a 3D lidar (Beul et al.); the products fly on cameras.

### When, Beside Whom And In What Aisles

- **Aisles from 1.27 m.** Corvus flies very narrow aisles, with a
  "minimum width of 50 inches" (MHL News;
  [New Equipment Digest](https://www.newequipment.com/home/product/55290381/corvus-one-enables-lights-out-drone-powered-inventory-audits));
  GNC's are 70 inches (1.78 m) and the drone some 46 (1.17 m) across
  (DroneXL). Gather AI's Starling flies 1.35 m, its DJI 1.63 m (ModalAI).
- **At a walking pace.** Corvus flies at "walking speed" (MHL News); a
  drone slows, turns and holds for a read (RFID Journal). The speed is
  the reading's, not the flight's.
- **At night, or in an aisle closed for it.** Verity "flies at night"
  (JLL), IKEA's while the sites are closed (Popular Science); Corvus's
  customers often fly the third shift, when the warehouse is dark; the
  rule for people is "if you see a drone in an aisle, just don't go in
  until it's done" (IEEE Spectrum). Gather AI's aisle is closed with
  cones, the flight in a break or near a shift's end (Barrett).
- **What brings one down.** At GNC each aisle is walked before its flight:
  a flap of wrap left loose where a box was cut out is drawn into a rotor
  (DroneXL). Vimaan says the same of any loose thing, and of a lithium
  battery falling from 30 feet (Vimaan).
- **A drone that cannot go on stops softly.** Verity's, in an aisle wholly
  blocked, waits until its battery runs down, then lands and shuts down
  (RFID Journal).
- **The battery is the cycle.** Flights of 25 to 30 minutes at GNC
  (DroneXL), of "around 20 minutes" at Maersk, where a drone gone to
  charge is relieved in its aisle by another (RFID Journal); ten minutes
  of flight to twenty of charge at IKEA (the search's reading). The ground
  robots' and the tethers' whole argument is this one.
- **Cold.** Gather AI and Corvus both fly down to -20 °F (Modern Materials
  Handling; Robotics 24/7).
- **No aviation rule and no weather indoors** (FreightWaves).
- **Not everywhere it was put, and not much of it measured.** At Maersk's
  first site with Verity's drones they no longer fly, and no reason is
  given
  ([Supply Chain Dive](https://www.supplychaindive.com/news/Maersk-verity-drones-warehouse-management/628296/)).
  The review calls the research "still single-UAV and simulation-heavy,
  with few fully autonomous real-warehouse deployments", says that
  "multi-drone coordination/safety remains unresolved" and that "dynamic
  warehouse environments are under-studied" (Drones, 2026).

### What It Means For A Mission Here (Proposals)

Roadmap item 65 is this mission as a proposal, with its stages.

1. **Of the missions read, this is the nearest to the core, and not the
   simplest.** The products' inspection is of the open air and their
   following is high and on GNSS; the count is indoors, without GNSS or a
   compass, in the dark, on a map kept between flights. One of the three
   sellers builds on PX4 and ROS with the same parts (a visual-inertial
   estimate, a volumetric map, a planner, all on board), and another on
   the VOXL 2 that roadmap item 37 supports. What it needs beyond the
   mission is a world, a reading camera, a decoder and narrower aisles
   than the stack flies.
2. **The aisles are what the stack cannot do today.** By K110 a viewpoint
   stands clear 1.40 m from a surface (the envelope's 0.82 m at rest, the
   estimate's 0.33 m, a voxel of 0.25 m): an aisle flown down its middle
   with that margin is some 2.8 m wide. The products fly 1.27 to 1.78 m,
   and with a vehicle larger than the x500. What binds is the envelope's
   margin and the voxel, the safety's own numbers; whether they are
   narrowed is a question of its own, measured first.
3. **The flight is the two missions already here.** An aisle's route flown
   bay after bay is the patrol (R10); a rack face looked at from
   viewpoints at a set distance is the inspection (R11, F25), the face
   given as the box it is, flown level by level instead of round a box.
   What is new is the reading and the tie of each reading to a place.
4. **Reading a code is not a network's work.** Decoders of QR codes, of
   one-dimensional codes and of tags are classical and open (ZXing-C++,
   ZBar, OpenCV's detector, AprilTag 3; their licences are named from
   memory and are read before any is proposed). What the products add with
   networks (text, dates, counts of cases) stays a proposal for the owner
   (roadmap item 50).
5. **The camera decides more than the code.** The pair's picture is 1 280
   pixels over 120 degrees: 3.8 mm a pixel at the 1.4 m of proposal 2 (a
   pinhole's arithmetic, not a measurement). A pallet's GS1-128 needs 0.25
   to 0.5 mm a pixel, a lens of 13 to 26 degrees over the same pixels at
   that distance; a tag of 146 mm (AprilTag 36h11) is four or five pixels
   a cell and is read as the camera is; the lidar set's thermal camera
   reads no print. Either the simulated warehouse carries large codes,
   which is the owner's idea as said, or the vehicle carries a reading
   camera, with its cost in the renderer.
6. **The speed is the reading's.** A code is read from a frame held still
   or a slow pass without blur; the programme's speed (R3) binds the legs
   between the aisles, not the passes along them.
7. **An empty place is the memory's to tell.** The products find it with a
   network over pictures; here the obstacle memory already says whether a
   storage position holds a surface. Occupied without a code read, a code
   read where none is expected and empty where one is are three findings
   with no network in them.
8. **Aisles that look alike are a risk to the loop closures** (roadmap
   item 41): a closure on the neighbouring aisle. A tag at each aisle's
   end, or the location labels a warehouse already carries on its beams,
   gives an absolute fix by a program, as the inspection's study proposed
   one fiducial at the start; the worlds' bundles hold a fiducial model
   already. To measure before building: how often the memory's place
   recognition takes one aisle of a simulated warehouse for another.
9. **A closed aisle is an aisle the station does not order.** Verity
   closes an area by configuration; here a prohibition comes from a
   measurement alone (I2), so nothing is written into the memory.
10. **The comparison with the records is the station's.** The vehicle
    reports what it read and where, with the kept frame; what each place
    should hold is the station's file (roadmap item 59), and the code
    knows no warehouse by name (I5). The answer is a table of exceptions
    with a picture for each, for a person to judge.
11. **It needs a world, generated.** The two warehouses among the
    candidates are small and were set aside as primary; they check the
    loader. A warehouse made with a seed: rows of racks, levels, pallets
    with a unique code each as a texture, location labels, tags at the
    aisles' ends, aisles of several widths, the truth of every label, and
    the records' file with differences planted in it. Then the acceptance
    is measured: the share of the labels read and tied to their places,
    the planted differences found and none invented, no contact.
12. **The battery, the dock and the fleet are the other items'.** The
    return on a low battery exists (R1); a count longer than one battery
    and a station handing out aisles to several vehicles are items 47's
    dock and 48's fleet.
13. **What it will not do, to be said with it.** Only the front of a rack
    is counted; a pallet behind another and a label on the far side are
    not. The products answer with radio, which a simulator of cameras
    does not show.
14. **As a product it is a taken place; as a demonstration it is among the
    best.** Three funded sellers, a ground robot that counts faster, a
    rival's arithmetic against the battery and pilots that stopped. The
    project shows there what it claims everywhere else, measured against a
    truth, in a picture anybody understands, and it observes no person.
    Its worth to the project is that and two hard problems worked on:
    narrow aisles and corridors that look alike.

## Open Problems Read On 2026-12-20

The owner's discussion of 2026-12-20: five problems of drones that are open
or solved badly in the open, asked for, and near what this stack has.
Entered on 2026-12-23 with each source opened that day, but where a line
says it was not. What "here" names is built; every "take" is a proposal.

1. **PX4 has no supported obstacle avoidance for ROS 2.**
   - PX4's guide, "Path Planning Interface": the interface, the obstacle
     avoidance in missions and the safe landing "are no longer supported or
     maintained, and should not be used in any PX4 version"; "PX4 is now
     adopting more generic and scalable approaches", and the PX4 ROS 2
     Interface Library "allows complete replacement of PX4 flight modes
     with enhanced versions written using ROS 2".
   - The maintainers' call of 2025-01-15 (pull request 24172): "We have
     archived the ROS side of the avoidance some time ago", "the interface
     on the PX4 side is not actively maintained", "I propose to remove the
     interface on the PX4 side completely", since "with the introduction of
     external flight modes we have arguably a better way of implementing
     it".
   - PX4's forum, "Obstacle Avoidance on ROS2" (22 replies and 5670 views
     by 2026-12-23): "to this time there's no open source project by the
     PX4 team that supports ROS 2 and is maintained" (2024-08-01); OctoMap's
     occupancy is "very slow and should be replaced with the faster Bonxai
     implementation" (2024-05-30). "Is PX4 Avoidance Dead?" (2023-01) was
     answered that it "doesn't look properly maintained".
   - **Here:** the stack is such a mode already. It registers with PX4 as
     an external mode (K91, roadmap item 44), plans on a persistent D\*
     Lite and an MPPI that has an engine for a CPU (roadmap item 28), and
     builds without the simulator for an onboard image
     ([build_and_run.md](build_and_run.md)). **Take:** what stands
     between it and somebody else's vehicle is a package and a guide ("a
     PX4 vehicle with a depth camera or a lidar: install, set the mounts,
     fly to a point"), with the measures a reader asks for: the time to
     install, the flights, no contact, the speed and the clearance, on a
     CPU and on a GPU. It falls on roadmap items 27 and 61. It is the
     largest demand of the five and the nearest to what exists.
2. **"A Nav2 for drones."** On the ROS Discourse in 2023 the aerial group
   asked for "something like what Nav2 provides to the Ground Robots
   community" and summed its need as "an Aerial robotics navigation stack,
   aka the 'NAV2' for UAVs"; Nav2's maintainer had thought of "add-on
   repositories `nav2_aerial` & `nav2_height` (or similar)", a concept and
   no package. What exists are frameworks (Aerostack2,
   aerial-autonomy-stack, named above). **Take:** no work of its own.
   If the planner is exported (item 61), servers and actions in Nav2's
   manner are the form its interface would take, and the way to that
   project's maintainers.
3. **A satellite signal jammed or spoofed: noticed, and the flight passed
   to the visual or the lidar estimate.** TII (2026-08-21) names the
   requirement as a chain, "full visual navigation, then visual tracking,
   then inertial dead reckoning", with "automatic re-lock the moment visual
   reference returns", and says of the interference that it does "not stay
   confined to a battlefield or a single military asset". A paper of 2025
   (Akkala and Allaka, IEEE; its abstract alone was read, the page refused
   the reading on 2026-12-23) detects the anomalies and hands the
   navigation to a localisation by a map and the visual-inertial estimate.
   Named by the discussion and not opened: a survey in IEEE Communications
   Surveys and Tutorials (2026), a Finnish report of 2025 on aviation under
   interference, the year's review of Aerospace America. **Here:** built,
   and the discussion did not know it. Roadmap item 39, stage 2: every fix
   is read against the estimator's prediction for one measurement of trust
   (`gnss_trust.hpp`), and lost, flapping, jammed, degraded, walking,
   jumping, replayed and mistimed fixes were each read on the next fix or
   within half a second and the trust returned 5.2 to 5.4 s after the fault
   ended, the estimate 0.3 to 1.5 m from the truth inside the windows.
   **Take:** nothing to build; a page of that record for a reader who asks
   exactly this, in the civil frame TII gives it (aviation, infrastructure,
   a city inside somebody else's interference).
4. **A precise landing and a dock.** PX4's precision landing "is only
   possible with a valid global position", and the simulation its guide
   describes is Gazebo Classic with the IR-LOCK beacon. A landing on a
   marker with a satellite signal is shown in the open (FOSDEM 2026,
   "Precision Landing with PX4 and ROS 2 using Aruco Markers", by PX4's
   maintainers, with a container and a repository promised). The open
   edges are a landing without the signal and one on a moving platform; of
   the second PX4's forum says (2025-10) that the experimental mode's
   setpoints become "extremely noisy" and that "the loose consensus is that
   this feature should exist outside of the flight controller firmware",
   and a thread of 2024 on feeding a landing target from ROS 2 ends with no
   working answer. **Take:** the dock, a stage of roadmap item 47 written
   that day, with its statistics: a rate of success is claimed by its
   interval, and a hundred attempts do not tell 0.92 from 0.98.
5. **FUEL and EGO-Planner beside this stack on ROS 2.** The known aerial
   planners stayed on ROS 1, whose last distribution ended in 2025 (by the
   discussion); they are carried over by those who need them: FUEL
   reproduced on ROS 2 with PX4's offboard (PX4's forum, 2026-07-02; no
   repository and no licence in the post), ETH's terrain navigation
   brought to Humble by the aerial group (its status report of 2023-11).
   **Take:** to carry another's code over is worth little; to fly a known
   planner through the same worlds by the same measures is worth much, and
   is roadmap item 57's first foreign stack (its table of candidates holds
   two EGO-Planner ports on ROS 2). Both are GPL: flown beside, never
   taken (the licence rule below).

In the discussion's order: the first is the main one; the third is second,
and is a matter of showing what is built; the fourth is the shortest to
measure; the fifth waits for item 57's harness; the second is the form of
the first.

## Read On 2026-12-23: A Standard For Agents And Devices, A Photogrammetry Tool, A Simulator

Three things the owner sent, each read on its own pages and weighed against
this project; nothing of them is built.

- **The Model Hardware Standard** (Anthropic with HHMI Janelia, a research
  preview since 2026-08-27; extended on 2026-12-16 with Arm, which
  contributed its Device Connect, from laboratory instruments to robots,
  sensors and factory equipment). By the announcements' coverage: one way,
  whatever the model, for an agent to find devices on a network, read what
  each can do from a description of the device, and ask it to act; built
  on the Model Context Protocol; the device's owner decides which agents
  connect and what they may ask, and "individual devices enforce their own
  safety limits", the ability to ask parted from the authority to execute;
  AWS, Infineon, NXP, Oracle and Universal Robots are named as joining or
  exploring; to be opened as source at a date not given, more of it
  promised for the first half of 2027. No specification and no repository
  is public, and no coverage names a drone or ROS. What bears on this
  project: (1) `PKU-YuanGroup/OpenMHS`, the registry whose card of this
  repository [forks.md](forks.md) records, is a third party's catalogue
  under the standard's name and not the standard; (2) the surface an agent
  would be given here exists and is narrow: the flight supervisor's
  commands over MAVLink (a goal, a stop, a landing, a return home, the
  survey's volume, a patrol, an inspection:
  [supervisor_interface.md](supervisor_interface.md), roadmap item 59), the
  arming and the mode never (K29), and the limits kept on the vehicle by
  the supervisor and the invariants whatever is asked, which is the
  standard's own division. **Take:** nothing until a specification is
  public; then a device description of the supervisor's interface is a
  small thing to write and the station's stage 1 the place to try it.
- **Parallax3D** (`droneparallax3d/Parallax3D`, AGPL-3.0; IIT Roorkee; a
  desktop program for Windows on OpenDroneMap): drone photographs into a
  point cloud, a textured mesh, a surface model and an orthomosaic, offline,
  with satellite logs and ground control points if there are any. It asks
  of its input about 75 percent of overlap forward and 60 to the side. It
  is a consumer of an inspection's frames and nothing of a navigation
  stack. **Take:** no code (AGPL, and nothing to take it for); the overlap
  it asks is the figure an inspection would be planned by if its frames
  were meant for a model and not for a reader (R11 counts a surface as
  covered once one frame sees it; an overlap between frames is not a
  measure today).

- **PteroSim** (`PteroLabsAI/PteroSim-UAV-Simulator`; PteroLabs AI, whose
  co-founder showed it in an interview of Think Autonomous, a school of
  courses for engineers of self-driving cars, on 2026-12-04: eight drones
  with depth cameras through a forest, a planner on ROS 2 sending points to
  PX4). By its README: a simulator of aircraft on Unreal Engine with
  JSBSim's flight dynamics, PX4 and ArduPilot in the loop with lockstep, an
  IMU, a satellite receiver, a barometer, an airspeed sensor and a camera,
  a Python API; proprietary, "free for non-commercial, personal, and
  academic use", its free tier one vehicle and two hours a session; it is
  among PX4's community-supported simulators. Its README names no lidar, no
  thermal camera and no ROS 2. **Take:** nothing now. It cannot stand in
  roadmap item 57's benchmark or in CI (closed, not to be redistributed,
  no commercial use, where this project is MIT and its acceptance is meant
  to be rerun by anyone); it lacks two of the sensors both sets fly on; and
  the development host does not hold real time on Gazebo's own cameras
  (specification A17). What it has that Gazebo's x500 does not is the
  airframe's aerodynamics; what a second renderer would test, the stereo
  estimate on other pictures, recorded data tests better (item 51). To send
  its author the feedback he asks for on PX4's forum, or to offer the
  school an interview, is the owner's.

## Read On 2026-12-26: A Camera Board That Runs The Estimator

One thing the owner sent, read on its own pages; nothing of it is built or
bought.

- **TideSense** (`HumpbackLab/tidesense`; the notice in
  [CircuitDigest](https://circuitdigest.com/news/tidesense-open-source-camera-boards-run-visual-inertial-odometry-onboard-for-gps-free-robots)
  of 2026-12-23; about 570 stars, 269 commits, no release; corrected on
  2026-12-27 from the repository's own pages, the maker's shop and its
  post, at the owner's word). Two open boards
  that carry a visual-inertial estimator themselves. The stereo one: a
  Sophgo SG2002 (a Cortex-A53 with a small tensor unit), two OV9281
  global-shutter sensors 50 mm apart, an SC7U22 or LSM6DSO IMU; the Nano:
  a HiSilicon Hi3516CV610 (a Cortex-A7), one OV9281. What is worth the
  reading is the timing: every tenth interrupt of the IMU fires the frame
  sync of both sensors, so a frame's exposure is a known IMU sample and no
  stamp of software (20 or 20.8 frames a second beside 200 or 208 IMU
  samples). On the stereo board SchurVINS or OpenVINS runs with a
  correction at every frame and the IMU's prediction between; the tensor
  unit can give a depth map of 320 x 200 beside it. It records the pair
  with the IMU and exports EuRoC or a ROS bag, calibrates the pair and the
  camera to the IMU from a browser tool, and reaches a computer as a
  network device over USB; ROS 2 is optional. To an autopilot it speaks
  MAVLink 2: `ODOMETRY` on a UART (the board's U10), corrected poses at
  about 20 Hz or IMU-predicted ones with a velocity, the output paused when
  tracking is lost; for PX4 the README asks for the FRD frame and for
  `listener vehicle_visual_odometry` read with the propellers off before
  any fusion (`scripts/schurvins/README.md`). The maker's shop lists the
  stereo board at $89 and the Nano at $69 (shop.humpbacklab.com; both read
  sold out on 2026-12-27, the owner's reading: the shop's front page shows
  the prices and no stock). A drift figure exists, of one kind: a walk
  through an office and back, 133 m by the estimator's own count, ended
  1.02 m from its origin (0.77 percent), and several such walks 0.5 to 0.9
  percent
  ([the maker's post](https://humpbacklab.com/en/blog/posts/tidesense-vio-office-drift-test.html)):
  the end point alone, the return to the start by eye, no reference
  trajectory and no path length but the estimator's. What it still does not
  say: no trajectory against a truth (the notice's own advice is to record
  and compare before trusting it), no power and no mass. The licences: the boards' designs CC BY-NC-SA 4.0, the browser tool
  GPL-3.0, SchurVINS and OpenVINS GPL-3.0, the repository's own code not
  stated.
  What bears on this project. (1) The trigger is the plain form of what
  roadmap item 27 asks of real sensors, the sensors' synchronisation: one
  clock, the exposure tied to the IMU's sample, with no microcontroller hub
  beside. (2) As the recorder of roadmap item 51 (recordings of our own
  before a vehicle exists) it has the right timing and the wrong geometry:
  50 mm of baseline is a quarter of the simulated pair's 0.20 m, so its
  depth serves the estimator and not the braking contract
  ([hardware_builds.md](hardware_builds.md), the cameras' table, where the
  D435i's 50 mm is refused for that), and it cannot be bought by a price
  list today (sold out). (3) An estimator on the camera's own processor,
  at $89 with the pair and the IMU, takes its share off the onboard
  computer and reaches PX4 by the message the autopilot already fuses,
  which is what a product's bill of materials wants; the cost is an
  estimator that is not ours, under GPL, whose one published figure is an
  end-point drift of 0.5 to 0.9 percent of an indoor walk with no
  reference: the order of the half percent of the path our stereo
  estimate's sigma carries (specification K95), and not yet a measurement
  one can stand on. By the licence rule below nothing is taken from it
  but the idea of the trigger: a design that is non-commercial cannot go
  into a product, and GPL code is not taken. If a board is ever in hand,
  the measurement is the one made for OpenVINS on 2026-10-27
  ([localization.md](localization.md), K50): its recording through our
  estimator and its estimator's trajectory beside ours.

## Read On 2026-12-29: A Detector Of What Moves, From A Camera That Moves

One thing shown to the owner privately: the manual of a commercial library,
its source sold under a licence, that finds moving objects in the video of a
moving camera, such as one on an aircraft. By the owner's word it is not
named here and only the approach is kept: nothing of it is taken, built or
bought, and no figure of its own is quoted.

- **How it is laid out.** It works on the picture alone, on the CPU, with
  no network and no GPU, on a gray frame scaled to one width for which
  every threshold is tuned.
  1. A dense optical flow gives every pixel its motion between two frames;
     a patch with little texture takes the motion of its neighbours.
  2. The background's motion is a smooth surface fitted to that flow (a
     polynomial of the place in the picture). A textured place weighs more
     in the fit, and a place that does not move with the surface loses its
     weight, so an object does not pull the surface to itself. The surface
     is subtracted.
  3. What is left is believed only where two more witnesses agree. The
     frame pair before shows the same motion at the same place of the
     scene: an object moves alike through many pairs, the flow's errors
     change from pair to pair. And the two frames themselves fit better
     when moved by the measured motion than by the background's.
  4. The residual is joined into blobs by like motion, and a tracker
     follows each thing by its picture and not by its blobs, so a blob the
     flow made up on the background does not move a track.
  5. A track becomes an object on evidence gathered over a few frames, and
     a blob counts for less where the picture around it is full of
     residual, since there the residual does not tell an object from the
     background.
  6. A second channel finds what the flow cannot follow, an object smaller
     than a flow patch that moves by more than its own size between two
     frames: the frames are compared directly after the background's
     motion, and the spot something has left is paired with the spot it
     has come to.
  7. Parts of the carrier that stand still in the picture are found and
     left out.
- **How it is measured.** Its quality bench draws objects of a known motion
  on the user's own videos and compares the detector's mask and boxes with
  them. Its speed bench makes one artificial video, the same pixels on
  every computer, which a checksum says. The result does not depend on the
  number of threads.

What bears on this project, for the following of a target (roadmap item
47). (1) A smooth surface is the background of a view from a height, where
the ground is one surface. This stack flies low between walls, where the
background's motion breaks at every edge of depth. It has what a detector
on the picture alone has not: the range of every pixel of the pair and the
vehicle's pose, so the background's motion can be predicted from geometry
and need not be fitted; a detector of motion here would subtract that
prediction. (2) The forward view of the following's first stage is the
hard case for any detector of this kind: a target that walks along the
camera's axis, ahead of the vehicle that follows it, hardly moves in the
picture against the background at its range. What tells it is its heat
(the thermal core) or its range changing as the walls' does not (the pair,
the lidar). Motion in the picture is then a second witness, for a target
that crosses the view, and not the first one. (3) Worth keeping as ideas
for the day a detector of the target is built: evidence over several
frames before an object is declared (the hysteresis item 47 asks of "it
moves"), the discount where the surroundings are full of residual, and
above all the bench: objects of a known motion drawn on frames of our own
flights measure a detector before any flight, which is the order this
project spends its flights in. (4) Such a detector is tried on the
camera's own frames, never on a video rendered for a viewer: the inset of
the vehicle's view in ours repeats two frames of three (read on the video
of r3840, 2026-12-29), and a detector that compares frame pairs sees
motion, none, none. By the licence rule below nothing but the ideas is
taken.

## Read On 2026-12-31: A Teaching Collection Of Robotics Algorithms

`AtsushiSakai/PythonRobotics`, sent by the owner with a review of its own
(the repository read there at `ef64608`; checked here the same day on
GitHub: 31283 stars, a `DStarLite` directory under its path planning, no
file with "mppi" in its name, no issue or pull request that names MPPI).
Plain Python with an animation beside every algorithm, written for a reader
who meets the idea for the first time; MIT by the review's reading.

- **What it has beside this stack.** A D\* Lite on a flat grid, written
  close to the paper's pseudocode, where this one is persistent on a 3D
  lattice and repairs its route as the map changes; a distance map on a
  plane where this stack keeps a 3D field; an EKF, a particle filter and
  ICP, and no visual-inertial odometry; one example for a drone, a flight
  along a given trajectory; no MPPI at all, which is this stack's local
  planner.
- **Nothing is taken into the stack:** it teaches, and it is not built to
  fly.

What bears on this project. (1) The way it is shown: first the picture,
then the code. Roadmap item 61's libraries are to be shown so, a picture or
an animation made by a script beside an example of thirty lines, and so is
a post about the stack. (2) What it lacks is what this project knows best,
and its rules say how an example is offered: an issue first, the code once
the issue is supported; Python alone, no new dependency, readable before
fast, an animation in matplotlib, a test and a page, one algorithm a pull
request. An MPPI example there would be written anew in Python, would carry
the author's name into a repository that is read widely, and would not
link to this project. A pull request and a comment are the owner's to send;
proposed, not begun, and behind the posts on PX4's forum and ROS Discourse.

## Read On 2026-12-31: A Relay Between Vehicles

The owner's question, with a review of its own: would a cheap "Wireless-N
WiFi Repeater" (the WR03 kind) serve as a relay between vehicles. The
review's sources are named by it and were not opened here; what it marks as
its own estimate is marked so below.

- **The device does not serve.** It repeats one network set beforehand,
  where vehicles that move need the route "who through whom" to change in
  flight; it has one radio for both directions, so every hop about halves
  the rate; it works at 2.4 GHz alone, which many transmitters of drones
  use (the review's estimate); it is fed from a wall socket; its working
  range is 0 to 40 degrees Celsius; and its firmware is closed, with
  OpenWrt's support for the model unknown and a like device carrying 2 MB
  of flash, too little for it (the estimate again).
- **How the teams of DARPA SubT did it** (their papers, by the review):

  | Team | The network | What came of it |
  |---|---|---|
  | CSIRO Data61 | nodes dropped by the robots, Ubiquiti UniFi Mesh access points (2.4 and 5 GHz) on their own power | the drop and the unfolding worked; the throughput halved at every hop |
  | CERBERUS (the final's winner) | a 5.8 GHz network of ground robots and dropped nodes | the drones were clients of the network and relayed nothing |
  | Colorado (third) | ordinary 802.11 hardware on ath9k chips, a node up to about 1000 dollars | batman-adv healed the link in about 10 s, meshmerize in about 1 s, at no more than about 10 Mbit/s |

  The network there was held by nodes that stand or drive; a relay that
  flies spends its battery on hovering (the review's remark).
- **What would serve, when vehicles exist.** For a map and video, a small
  router or board with OpenWrt and a mesh protocol (802.11s or batman-adv),
  better at 5 GHz and with two radios, one to the neighbours and one to its
  own clients, the model checked in OpenWrt's table of devices before it is
  bought. For commands, positions and intents, no Wi-Fi at all: a radio of
  the 900 MHz class, the frequencies a country allows read first.

What bears on this project. Roadmap item 15's stage 1, the link model, is
where this goes, with the figures above for its mesh class; its stage 2
comes before any hardware, since a message of about 200 bytes one to five
times a second fits a telemetry radio's 100 kbit/s for some twelve
vehicles by the payload alone, and today's exchange does not fit it; the
relay as a mission (item 47, after the fleet layer of item 48) is placed by
what the model shows. Nothing is bought and nothing is built on this.

## The Licence Rule

This project is MIT. Code may be taken, with its copyright notice kept, from
BSD and MIT projects (MRS, NTNU, Aerostack2, AirStack, CERLAB,
px4-ros2-interface-lib, voxblox, FASTER, MIGHTY, GSeg3D, visloc-rs) and, the files taken staying under their own licence, from Apache-2.0 ones (CIO-LIO). From GPL projects (FAST_LIO,
ROG-Map, EGO-Planner, FUEL), non-commercial ones (KR, Fast-Drone-250,
Agilicious) and those without a licence (SUPER, RACER) only ideas are taken,
in an implementation of our own. GBPlanner's "civilian use only" is not a
clean BSD: no code from it. Even from a permissive project an idea and a test
are usually the better thing to take than code.

## What To Take, In Order

1. The stack registered as an external PX4 mode (px4-ros2-interface-lib): the
   mode in QGroundControl, the pilot's switch, PX4's failsafes aware of it
   (roadmap item 44).
2. A staged failsafe (hover, emergency landing, landing without an estimator,
   motors off) and a manager of estimators (MRS) (items 44 and 39).
3. A safety filter between the MPPI horizon and the offboard that corrects a
   command by the distance field instead of refusing the horizon (NTNU's CBF)
   (item 44).
4. A short flight in CI (AirStack) (item 46).
5. A backup trajectory that always stops inside known free space while the
   main one may enter the unknown (SUPER, the idea alone) (item 53).
6. This page, linked from the README.
