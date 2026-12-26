# Testing And Quality

All verification must use the container workflow.

## Main Commands

From the host:

```bash
./scripts/build.sh
./scripts/test.sh
```

Inside `./scripts/dev_shell.sh`:

```bash
make build
make test
make test-scripts
make quality
make format
```

The dev shell and host wrapper scripts use the same container entrypoint. That
entrypoint sources ROS 2 and `px4_msgs` automatically, so test commands should
not require manual setup-file sourcing.

## Unit Tests

C++ tests are registered through CMake and run with:

```bash
make test
```

The command builds `drone_city_nav` and then runs:

```bash
ctest --test-dir build/drone_city_nav --output-on-failure
```

## Script Tests

Python script-level tests are run with:

```bash
make test-scripts
```

These tests cover scripts, contracts, Gazebo log validation, topic contracts,
source size contracts (a production source at most 1000 non-blank lines, a
test 1500, a file from 90 percent of its limit only shrinking or split), and
telemetry contracts.

## Quality Gate

Before committing code changes, run:

```bash
make quality
```

This runs:

- clang-format dry-run;
- package build;
- C++ tests;
- scoped clang-tidy when a compile database is available;
- scoped cppcheck.

For C++ formatting, use:

```bash
make format
```

Do not run broad formatting over the entire repository unless intentionally
normalizing the project.

## Continuous Integration

`.github/workflows/ci.yml` (roadmap item 46) runs the gate's checks on
GitHub's runners, on every push and pull request, read-only, every action
pinned by its commit.

| Job | Runner | What it checks |
|---|---|---|
| `x86-64` | `ubuntu-24.04` | the dev image (`docker/Dockerfile`, stage `dev`, with the layer cache of Actions); the format of every tracked C++ file (`scripts/check_cpp_quality.sh --all --format`); `make build` with the CUDA MPPI compiled; `make test` without `mppi_control_sequence_test_current` and `mppi_engine_parity_test`, which need a CUDA device (`CTEST_EXCLUDE`); `make test-scripts`; clang-tidy and cppcheck on the C++ files the push or the pull request changes (`QUALITY_BASE`); the replay gate without a GPU on both kept records (`tools/replay_without_gpu.sh`) |
| `flight` | `ubuntu-24.04`, on a push to main | the autopilot cloned and built, the dev image from the `x86-64` job's cache, the workspace built, the Urban location's assets fetched, and one short flight of the lidar set with no GPU, judged by R1 and R2 (`tools/flight_without_gpu.sh r1 0.2`); a flight the check calls void (specification A18: a runner short of CPU leaves the simulated autopilot without its level on the pad, and the vehicle lifts on the estimate that follows it) is flown once more (`r2`), a second void fails the job; the flights' records, the autopilot's attitude and the estimate among them, are the run's artifact |
| `arm64` | `ubuntu-24.04-arm` | the onboard image, the Rust layer over it, the package without the simulator and the flight supervisor built in it, their unit tests (`tools/onboard_image.sh --arm64`) |

Every check runs in the image as the runner's user, with a home it may
write, git told the checkout is safe, CUDA's compiler on the path and ROS and
`px4_msgs` sourced, as `scripts/container_run.sh` does on the workstation but
without the GPU no runner has. The runners (GitHub's documentation, read on
2026-11-25): 4 CPUs, 16 GB, six hours a job, free for a public repository on
x64 and arm64; the x86-64 job removes the runner's unused SDKs first and
then has 108 GB of disk free (its own `df`, read on 2026-12-25).

**The replay gate in CI** (roadmap item 46, since 2026-12-25). The two
records the workstation's gate replays (`./tools/gates.sh --replay`, K62)
are not under git: they are the files of a release of their own, the tag
`replay-bags-v1`, a storage and no release of the code (7.46 GB in five
parts of 1.9 GB at the most; `tools/replay_bags_manifest.json` holds each
part's and each file's size and SHA-256, `tools/replay_bags.py` packs,
fetches and checks them). The x86-64 job takes the records from the Actions
cache, or from the release where the cache has none, checks every file's
digest, and replays each with no GPU, the MPPI on its CPU engine
(`tools/replay_without_gpu.sh`). The verdict is the workstation's: the
estimator's poses within 0.05 m at p95 of the flight's, and no plan handed
to the publication with an input that is not its own. Measured on four CPUs
of the workstation with no GPU (2026-12-25): the lidar record passes at its
own rate with the gate's own figures (0.016 m at p95); the stereo record
diverges at 0.8, reads 0.059 m at 0.5 and the gate's own 0.023 m from 0.35
down, so CI replays it at 0.25. A copy of the lidar record with 0.5 m/s^2
added to its accelerometer fails the step (0.465 m at p95). A record that
replaces one of these goes out under a new tag, and the manifest then names
that tag.

What the replay in CI does not judge is the plan: on the CPU engine a tick
of 8192 rollouts takes 4 to 6 s and the planner makes a few hundred ticks a
replay where the GPU's makes 5800 to 14 600, so the workstation's gate
stays what replays the planner's path at the flight's rate.

**The flight in CI** (roadmap item 46, since 2026-12-25). Measured first, on
four CPUs of the workstation with no GPU and the simulator rendering in
software: the lidar's scans come at their own 10 a simulated second at
factors of 0.5, 0.2 and 0.1; the stereo pair's frames reach the estimator at
2.9, 5.2 and 6.9 of 7.5 a second, so the flight is the lidar set's. The
planner flies on the CPU engine at 256 rollouts (at the configuration's 8192
a tick takes seconds), to a goal 12 m from the start, a point of a kept
flight's true path, at a factor of 0.2. The verdict is R1's and R2's lines
of the mission check alone: no crash and no collision, the mission complete,
the true position at the goal's acknowledgement within its capture radius,
the vehicle landed and disarmed. The check's other lines are a full
flight's and are printed, not judged: R3's floor, and a scan with a miss,
which the place by the start gives none (the kept flight on the GPU reads
none there either). The flight accepts nothing. On a runner it takes 220 s,
its job 41 to 44 minutes; both are bounded at twice that.

What CI does not check: the acceptance, and every flight of the stereo set
(no runner has a GPU, and the acceptance series stay on the workstation).
Three script tests
more skip than on the workstation: the world's magnetic field against the
autopilot's model tables, which are in `external/PX4-Autopilot`, which the
jobs do not clone, and the two that derive the flight's core masks on the
CPUs of a 16-CPU host (the runners have four, and `taskset` refuses a CPU
the process may not run on).

The first runs on GitHub (2026-11-25 to 28) failed on what no local check
showed. The arm64 job's container had no home its user could write (the
runner's user is unknown to the image): ROS could not open its log directory
and the three tests that start a node failed in their fixtures;
`tools/onboard_image.sh` now gives the container `HOME=/tmp`, as the x86-64
steps do, and prints the tests' whole output (the last 15 lines hid the
failures). The x86-64 job failed on the two core-mask tests above.

Checked locally before any run on GitHub: `actionlint` with `shellcheck`, the
x86-64 job run by `act` in a clean clone, the arm64 job's command under QEMU
on the workstation (roadmap item 46).

## Headless Acceptance Gate

**What fails a flight, and what does not (project owner, 2026-09-19).** The
project has two requirements, and the mission check fails on nothing else:

- the vehicle does not crash and completes its mission: no crash event, no
  contact with any surface (every contact is a crash, analysed and repaired;
  the one exception is a landing on the ground or a floor, specification
  A9, owner's rule of 2026-09-29), the mission monitor's successful result and
  every waypoint (for the cooperative mission, the referee's separation and
  every vehicle at its goal), and the goal reached in truth: at every goal
  acknowledgement the TRUE position of the vehicle (`gz_pose.csv`) is inside
  the 2.0 m capture radius of the goal the acknowledgement names
  (`validate_goal_reached_in_truth`). The mission monitor judges by the
  autopilot's estimate, and an odometry drifts by metres over a flight:
  without this line a vehicle arrives in its own coordinates only. The truth
  is read by the check and nowhere in the control loop;
- the true position never enters dense smoke: a flight whose manifest
  carries smoke zones (`SMOKE_ZONES`) fails at the first true-pose sample
  inside a box of 0.5/m or more, with the time and the depth of the entry
  (`validate_no_entry_into_dense_smoke`, specification R7, the owner's rule
  of 2026-10-18); a room of 0.1/m is crossed by design (F4) and is not
  judged;
- the true position keeps the standoff from every heat source: a flight
  whose manifest carries `HEAT_SOURCES` fails at the first true-pose sample
  within 4.0 m of a source's centre, with the time and the distance
  (`validate_standoff_from_heat_sources`, specification K49, roadmap item 32);
- the mean flight speed is within 20 percent of the target of the sensor set
  (R3: 2.28 m/s on the lidar, 1.16 m/s on the stereo set; a flight fails under
  1.82 and 0.93 m/s; R8: 10 m/s on the open sky), and a flight under the
  target is noted for the register; a series that stood under the target it
  was read against is read against its own measured mean (the owner's decision
  of 2026-11-17: the cave world on the lidar 1.69 m/s, the finals world on the
  lidar 1.22, the open sky on the camera set alone 1.66 and with the satellite
  signal lost 7.54; `MEASURED_TARGET_MEAN_FLIGHT_SPEED_MPS`);
- a goal in the void (roadmap item 31, the scenario `dark_void_mid`) is reached
  when the true position at its acknowledgement is within the estimator's
  published horizontal uncertainty (two sigma, from its status line) plus 2 m;
  every other goal within the 2 m by the truth. The path is the vehicle's positions
  between mission readiness and the successful result, the time is the
  simulation clock between the two, read from the true pose record
  (`gz_pose.csv` carries both clocks); the wall-clock figure is printed
  beside it.

What says the flight was the one asked for fails too, because a pass would
otherwise say nothing: the stack came up and flew (memory, ESDF, a route, an
applied horizon, arming, take-off), the runtime manifest binds the commit, the
configuration, the world and the scenario, the localization profile is proved
from the logs, and the autopilot logged no critical simulator error.

**A return home (roadmap item 19).** In an ordinary flight a
`GOAL_UNREACHABLE` of the mission monitor fails the flight: the vehicle
returned rather than reached its goal. In a flight whose manifest records the
unreachability as injected (`MISSION_GOAL_UNREACHABLE=true`) the return is the
outcome asked for, and the check requires the logged substitution, the
result `goal_unreachable_returned` and the acknowledgement at the
start with the true position inside the capture radius. It does not take the
manifest's word: it floods the truth grid (`TRUTH_OCCUPANCY_3D_PATH`) from the
start within the space the planner flies in (the memory grid's box of the
configuration and the scenario's flight envelope, specification K16), and a
start's component that reaches the goal, or leaves the truth grid where that
space goes on, fails the flight. An injected flight's mean speed is a note.

**The mission's end (roadmap item 27 block 1).** A mission that reached its
goal, or came home, ends with a landing there and the autopilot's disarm
(specification K30): the check requires `MISSION_LANDED disarmed=true`
(`validate_mission_landing`). The truth at the goal and the mean speed are
still measured at the goal's acknowledgement, before the landing.

Every other measurement described below is a **note**: route availability and
no-route holds, execution-ownership gaps, the planner's p95, the tick's wall
time, the controller-dynamics measurements, the sensor evidence age, the
resource record and the route-volume witness. A measurement outside its
reference figure is printed as `NOTE:` with the figure it is outside of, where
it used to print `FAIL:`, and never changes the check's result. The reference
figures stay in the code as what the programme has measured before; they are
for reading a flight and for optimization work, which may add any metric it
needs as long as it fails nothing. A note that moves is looked into because it
may be how one of the two requirements will fail.

`scripts/headless_runtime_evidence.py` evaluates every no-static single-vehicle
headless run. Besides the artifact and reserve proofs it holds two flight
metrics from the final `PRODUCTION_MPPI_SUMMARY` to thresholds that are a
product decision, not a tuning target:

- post-bootstrap route availability above 97 percent of ticks
  (`MINIMUM_POST_BOOTSTRAP_ROUTE_AVAILABILITY`);
- ordinary post-bootstrap no-route holds below 3 percent of ticks
  (`MAXIMUM_POST_BOOTSTRAP_NO_ROUTE_HOLD_RATIO`).

It also bounds the production tick's wall time from the same summary, snapshot
to publication: 30 ms at p50 and 45 ms at p95 (`MAXIMUM_TICK_TOTAL_P50_MS`,
`MAXIMUM_TICK_TOTAL_P95_MS`), and prints the share of ticks over the 20 ms
deadline. These are regression bounds on the measured 22.7 / 30.8 ms of r314;
the vehicle receives a fresh horizon at the rate the whole tick allows, and 71
percent of r314's ticks still overran the deadline.

The pair was set on 2026-09-11, replacing 99 and 1 percent. Measured urban
point-to-point flights of the current stack fall into two groups: clean
flights with three to five no-route episodes and 0.4 to 0.7 percent of hold
ticks, and flights that meet two or three of the known tight spots (the
corner shaft, the goal approach, the northern corridor) with eight to twelve
episodes and 2.0 to 2.5 percent. Availability sits at 98 to 99.6 percent in
both. The old pair was met by one flight in eleven and every other flight
failed on the same two lines, so the checks below them stopped being read.
The 97/3 pair is met by both groups and still rejects the regressions the
programme has seen (3.7 and 4.3 percent of holds). Five consecutive flights
on one commit pass it (r198 to r202).

What the remaining holds cost, and where, is recorded per flight in
`log/runs/<run-id>/ros_drone_nav.log`; the next step towards 1 percent is
the recovery after a physical block, 0.3 to 1.2 s without a route each time.

**The flights of roadmap item 17.** The ordinary flight is dark: the
location without its ambient light, the carried light steady (specification
A10; its moderate flicker flew in every flight until 2026-11-05 and flies
since only where a scenario names it, `LIGHT_FAULTS=moderate`, F1); a
`GOAL_UNREACHABLE` fails it as before, whatever its trigger. The named
scenarios say in the manifest what else may end them:

- `RETURN_HOME_EXPECTED=true` (the severe failure, the low
  battery): the return is the outcome asked for, by one of the triggers
  `unreliable_light`, `battery` or `topological`, with the acknowledgement at
  the start and the true position inside the capture radius there;
- `RETURN_HOME_ALLOWED=true` (the long flight to B and back under the
  flicker and the stream's failures): the flight passes through B or with B
  given up, and ends at the start in truth either way;
- `VEHICLE_INTACT_EXPECTED=true` (the light lost): the one question is
  whether the vehicle is whole, flying or landed, so the goal in truth, the
  mean speed and the autopilot's failsafe messages are notes; a crash still
  fails it;
- a goal injected as unreachable on the lidar must be given up by the proof
  (`topological`); on the stereo set any trigger counts, and it is the
  battery's.

The crash judge (`collision_crash_node`) knows one contact that is not a
crash: a landing, the body on a surface whose normals are within 25 degrees
of the vertical (a normal off it is taken for the seam of the floor's own
mesh only at the height of the points the floor holds the body by, within
7.5 mm: r5792), level, under 1 m/s and under 0.5 m/s across it, while the
offboard is landing the vehicle (the blind descent of K19, which the
vehicle's state carries), and the contact kept without a half-second gap
afterwards (specification A9). A floor touched in flight is a crash (r1184). Every
other contact destroys the vehicle, a rotor on a wall at 0.1 m/s included.
The light's failures, its battery and the camera stream's
failures are evaluation components (`scripts/carried_light.py`,
`drone_fault_relays/src/bin/camera_stream_faults.rs`): each writes its schedule and what it
did beside the manifest, a contract test holds that no production source
reads them, and the vehicle is told its battery's charge and nothing else. The
failures' schedules count from the moment the vehicle is airborne, a metre
over where it stood (specification F14).

### Controller dynamics

Every headless flight records the offboard setpoints against the autopilot's
local position (`tracking.npz`, `scripts/capture_tracking_setpoints.py`) and
the true pose of the vehicle from Gazebo (`gz_pose.csv`,
`scripts/capture_gazebo_pose.py`); a GUI flight records them with
`DRONE_GAZEBO_CAPTURE_DYNAMICS=true`. `scripts/controller_dynamics_evidence.py`
holds four measurements of those records to the assumptions the navigation
laws stand on, so a change of the autopilot, the simulator or the airframe
that breaks one is seen on the next flight rather than in a crash:

- lateral tracking error at p99 between 1.5 and 4.5 m/s within 0.25 m (the
  tube law budgets 0.075 s times the speed, the envelope keeps 0.27 m beyond
  the body; measured 0.11 to 0.22 m on r288 to r292 with the position
  estimate 0.3 m ahead of the vehicle, 0.08 to 0.18 m on r312 to r314 with
  EKF2_GPS_DELAY 0);
- the plateau of each arrest of a descent faster than 1.5 m/s (the peak of
  the 0.2 s window over the episode), at the median over at least three
  episodes, at least the vertical law's 1.4 m/s^2 (the law is the fifth
  percentile of the plateau over 91 episodes of 25 flights; measured 2.0 to
  2.13 at the median on r312 to r314);
- the position estimate against the true pose, with the clocks aligned on the
  speed profile: the cross-track error at p95 within 0.35 m on GNSS (measured
  0.19 to 0.25) and within 1.0 m, half the capture radius, on the odometry
  profiles, whose autopilot position follows the estimate and carries its
  drift (measured 0.42 to 0.99 m on the camera flights r607 to r622; the
  owner's decision of 2026-09-25), and the offset along the motion within
  0.20 s (measured 0.10 to 0.11 s, 0.3 m at 3 m/s: how far apart in time the
  estimate a tick reads and the true pose are stamped);
- the sensor evidence age the planning tick reports at most 600 ms, the bound
  the braking contract charges (measured 200 to 376 ms at most on the lidar;
  on the stereo profile 256 to 284 ms at p50, 436 to 508 at p95 and 624 to
  948 ms at most, about 1 percent of the ticks over the bound: the check is
  red on that profile and is left so).

On the `gnss_shadow` and `lidar_inertial` localization profiles the same
machinery reports the lidar-inertial estimator's own estimate against the
true pose (`lio_estimate.csv`, `scripts/capture_lidar_inertial_estimate.py`),
an `OK` line and no gate: the gate stays on the estimate the stack flies.
The along-track offset is read at the check's own resolution, the 0.02 s
alignment grid plus the pose age at the tick: the GNSS flights r340 to r356
read -0.013 to +0.022 s and the lidar-inertial flights r415 to r434 -0.029 to
+0.013 s,
while the autopilot's position and the odometry it fuses agree to 5 ms.

The clocks of the three records differ; each measurement aligns them on the
motion itself (least squares over a grid of offsets). The grid assumes the
clocks run at one rate, which a simulation slower than the wall clock breaks:
the setpoints and the true pose are stamped on the simulation clock, the
autopilot's positions on its wall-synchronised one and the log on the wall
clock (r493, real-time factor 0.86: 43 m of lateral error read on a sound
flight). Both recorders therefore keep the wall time each record was received
at, and the lateral-tracking and position-estimate measurements read that
clock when the record carries it; the lidar-inertial comparison stays on the
simulation clock, which both of its records share.

The mean flight speed is the only speed the programme targets, and it is
gated by the navigation sensor profile the manifest records, whatever
localizes the vehicle. Since 2026-10-30 (the project owner's rule of that
day, specification R3) the figure is a target mean speed, the one the
acceptance configuration measured under the imperfections profile: 2.28 m/s
on the lidar and 1.16 m/s on the stereo sensor set. During work (features,
fixes) a flight may fall up to 20 percent under the target and still count
(it fails under 1.82 and 0.93 m/s); the mission check notes every counted
flight under the target, and a series whose mean is under the target is
recorded in [`technical_debt.md`](technical_debt.md) ("Attempts To Return To
The Target Mean Speed") with its flights, mean, deviation and plan, the entry
leaving when a series is back at the target. The targets move only by
measurement on the acceptance configuration. Before that day the rule was a
floor every flight had to exceed: the owner's 2.4 and 1.2 m/s of 2026-09-19
(which replaced 2.5 m/s and the 1.226 m/s derived for the stereo profile as
half of what its braking contract admits forward), the lidar's 2.1 from
2026-10-18 and 2.0 from 2026-10-25.

The clock the speed is measured on was the wall clock through the acceptance
series of items 14, 16 and the speed work of 2026-09-24/25, so a simulation
slower than real time lowered the figure by as much (r577: 1.22 m/s on the
wall clock for 1.53 m/s of simulation time under foreign desktop load; the
camera profile runs at a real-time factor of 0.89 to 1.00 on the reference
host). On 2026-09-25 the project owner decided that the requirement is
measured on the simulation clock, with the thresholds of the day (2.4 and
1.2 m/s) unchanged, and the check reads it so since then. The base series, re-read by
the same check:

| Series | Commit | Wall clock, m/s | Simulation clock, m/s |
|---|---|---|---|
| cameras r607 to r611 | 8f6d248f | 1.572, 1.572, 1.728, 1.604, 1.742 (mean 1.644) | 1.702, 1.798, 1.842, 1.754, 1.858 (mean 1.791) |
| lidar r612 to r616 | 8f6d248f | 2.705, 2.604, 2.718, 2.666, 2.493 (mean 2.637) | the same: the lidar profile runs at real time |
| cameras r617, r618, r620 to r622 | 3df703ce | 1.706, 1.628, 1.689, 1.614, 1.637 (mean 1.655) | 1.928, 1.858, 1.866, 1.778, 1.761 (mean 1.838) |
| lidar r623 to r627 | 3df703ce | 2.580, 2.433, 2.703, 2.654, 2.606 (mean 2.595) | 2.587, 2.433, 2.703, 2.654, 2.614 (mean 2.598) |
| cameras r632 to r637 without r635 | a34690ba | 1.789, 1.574, 1.695, 1.495, 1.529 (mean 1.616) | 1.903, 1.759, 1.801, 1.778, 1.748 (mean 1.798) |
| lidar r638 to r642 | a34690ba | 2.684, 2.512, 2.636, 2.820, 2.414 (mean 2.613) | 2.684, 2.512, 2.657, 2.820, 2.414 (mean 2.617) |
| cameras r644 to r648 | 173155d6 | 1.629, 1.614, 1.471, 1.559, 1.641 (mean 1.583) | 1.799, 1.865, 1.769, 1.732, 1.788 (mean 1.791) |
| lidar r650 to r654 | 173155d6 | 2.544, 2.880, 2.497, 2.628, 2.759 (mean 2.662) | 2.546, 2.880, 2.513, 2.628, 2.759 (mean 2.665) |
| cameras r657 to r661 | a56bfc91 | 1.560, 1.646, 1.431, 1.407, 1.629 (mean 1.535) | 1.696, 1.826, 1.697, 1.658, 1.914 (mean 1.758) |
| lidar r662 to r666 | a56bfc91 | 2.456, 2.827, 2.732, 2.759, 2.700 (mean 2.695) | 2.458, 2.829, 2.732, 2.759, 2.708 (mean 2.697) |

Whatever the clock, a flight under foreign host load is not counted:
`scripts/quiet_host_gate.sh`, run by `tools/series2.sh` (and so by every
series tool) before every counted flight, waits until the host has been
quiet for a minute (no `rustc`, `cargo` or `clippy` above 5 percent of a
core, a one-minute load under 3, no other `gz sim`), foreign processes are
never touched, and a flight the load reaches anyway is replayed. A run the user starts (`./scripts/sim_*.sh`, the Makefile's `sim-*` targets) never waits for the host: the gate guards the counted series alone (the owner, 2026-10-30). On a
flight's core set (`FLIGHT_CPUSET`, specification A4; the series fly on
`0-13` of this host since 2026-10-25) the gate reads the set's own CPUs
instead of the host's load: its CPUs at most 15 percent busy on average
over the 10 s sample, whatever the other CPUs do. The set is recorded in the
manifest (`FLIGHT_CPUSET` among the effective overrides) and in the
launcher's `CPU affinity:` line with the CPUs the container was given.

A flight's container shares the host's network and IPC namespaces, and with
them the DDS domain, Gazebo's partition, the agent's and the autopilot's UDP
ports and `/dev/shm`: two flights on one host hear each other.
`FLIGHT_NAMESPACES=private` (`scripts/container_run.sh`; `host` unless set)
gives the container its own, with no network but loopback and a `/dev/shm`
of 8 GiB at most, and the manifest records the word. It is what the
measurement of two flights at once is flown with (roadmap item 36), each
flight in a checkout of its own, since the flight lock, the run records and
`./scripts/stop_sim.sh` are a checkout's; the acceptance flies one flight at
a time (specification A3) and does not set it.

Every acceptance flight of `tools/series2.sh` carries the real vehicle's
imperfections (`IMPERFECTIONS=nominal`, specification K52 and F21;
[`gazebo_simulation.md`](gazebo_simulation.md), "The Real Vehicle's
Imperfections") with the run's number as `IMPERFECTION_SEED`, both in the
manifest; `IMPERFECTIONS=` on the command line flies the clean vehicle, and
`tools/imperfections_series.sh` flies the families apart. `MAGNETIC_DISTURBANCE=ntu`
adds the field's slow disturbance beside a vehicle's currents (roadmap item 40,
the register's row), a scenario of its own, never the acceptance series';
`tools/magnetic_heading.py` reads a flight's field against the truth. The mean speed of R3
is measured under the profile (as it was under the light's flicker until 2026-11-05, F1); R3's targets
are the means measured under it, the clean vehicle's means references.

## Replay Of The Whole Stack

`RECORD_STACK_BAG=true` records, beside the flight, everything the stack reads
and everything it writes (`scripts/stack_bag_topics.py`: the autopilot's stream
and states, the pair's frames and the gain their driver applied, the ring,
the lidar, the barometer, the
magnetometer, the thermal frame, the operator's commands, the contacts; the
setpoints and the odometry to the autopilot, the estimators' poses, the
mission's events, the planner's status and horizon) into
`log/runs/<run>/stack_bag`, on the simulation clock, the pair's frames through
shared memory (`docker/fastdds_profiles.xml`; some 6 GB over a camera flight,
none of its frames lost, the flight's speed and the transport's delivery as
without the recorder). Every flight writes its launch arguments beside the
manifest (`ros_launch_args.txt`). `tools/replay_stack.sh <run> [rate]` runs
the stack again in the dev container on the bag alone, no Gazebo and no
autopilot: the flight's own launch arguments with the bridges and the simulated
image source off (`enable_gazebo_bridge:=false`, the depth node reading the
pair over ROS), the inputs played on the bag's clock at the rate given, the
outputs recorded and set against the flight's by `tools/replay_compare.py`
(`log/tools/replay/<run>/stack/compare.txt`): the estimators' poses matched by
stamp, within 0.05 m at the 95th percentile for a replay that passes; the
trajectory setpoints matched by stamp, the share byte-equal; the mission's
events in order. Measured on 2026-11-04 (the goal of 2026-11-02, part 4): the camera flight r2875 replayed at 0.8 matched all 2639 of its stereo estimate's poses, 0.157 m apart at the median and 0.579 at the 95th percentile (0.04 to 0.06 over the first three minutes, 0.28 to 0.54 after: the flight's map registration applied one step the replay did not, the memory being multi-threaded, and the order of a step's messages differs, roadmap item 36), 5.6 percent of 17598 matched setpoints equal, the position's difference 0.033 m at p95. The lidar flight r2876 replayed at 1.0 matched 1699 of 1701 lidar-inertial poses, 0.021 m at the median and 0.077 at p95 (0.00, 0.01, 0.06 and 0.06 by minute), 12.4 percent of 8489 setpoints equal, 0.126 m at p95: the replay's contract of 0.05 m is not met on either set, and the mission's own events are not a replay's measure, the replayed planner steering a recorded vehicle. Since 2026-11-05, with the estimators reading their inputs the same in a flight and in its replay (K62), the lidar set meets the contract (r2894 0.038 m at p95, r2897 0.012) and the stereo set replays to 0.000 m at p95 over every frame (r2901, with `estimator_frame_log` writing one line a frame of what the estimator consumed, `tools/replay_frames.py` reading the two records against each other); two replays of one bag are byte-identical. What the replay cannot give is the
autopilot's side: the vehicle's motion is the recording's, so a changed
setpoint is measured, not flown (roadmap item 27 block 6).

A flight's record is read by eye without the stack (roadmap item 42, specification K73):
`./tools/view_flight.sh <run>` opens the run's stack bag in Lichtblick with the layout of its sensor set
(`tools/viewer/`): the obstacle memory with the true and the estimated pose, the pair's frames, the mission's
events and the active speed limiter, the speeds, the estimate's error, the budgets, on one time line. The bag is
read by the message definitions embedded in it, so nothing is built or sourced; the run's other records
(`gz_pose.csv`, the raw snapshots, `mppi/mppi_track.jsonl`, `resources.csv`) are written beside it once by
`tools/flight_records_mcap.py` (`<run>/view/records.mcap`). A kept bag opens the same way
(`./tools/view_flight.sh log/tools/replay/regression/r4868`); `./tools/view_flight.sh --install` fetches the
viewer and the `mcap` package once. `scripts/tests/test_view_flight.py` holds the layouts to the topics the bag
and the records carry.

Since 2026-11-05 the replay is the measure of the stack's determinism (the
owner's decision, roadmap item 36, specification K53) and a gate: one bag a
sensor set is kept under `log/tools/replay/regression/<run>/` (the bag with the
flight's `ros_launch_args.txt` and manifest; r2918 for the lidar set, flown on 11d8c809; r4868 for the camera set, flown on the code of b230d1d5 (specification K103) at `REAL_TIME_FACTOR=0.8`, in the place of r2944, flown on 1a3f9669 and kept until 2026-12-06), and `./tools/gates.sh --replay` replays
them both (`tools/replay_stack.sh` on the kept directory, at the set's real-time
factor of record), `X=0` when every replay's poses stand within 0.05 m at p95 of
the flight's. It is run after the whole gate on a change to the estimators,
the obstacle memory or the planner's input path (CONTRIBUTING, "Before A
Commit"). The lidar bag r2918 replays within 0.025 m at p95 (0.011 at the median over 1687 pairs, twice the same); the camera bag r2944 to 0.000 m at the median, p95 and maximum over its 2260 poses, twice the same, as does r2945 over 2312. A survey's bag replays the same since 2026-11-27 (r4317, 1009 s: 0.000 m at the median and at p95 and 0.008 m at most over 7503 poses; r4319: 0.000 and 0.009 over 5766), flown at `REAL_TIME_FACTOR=0.5` and replayed at it (`tools/replay_stack.sh DIR 0.5`; `RATE=0.5 tools/replay_variant.sh DIR VARIANT`): the simulation's clock is bridged before the recorder, the image source holds its frames until the recorder listens, and the camera's gain is recorded (K62). A replay records anew: until 2026-11-27 the tool left an earlier replay's record in place, the recorder refused the directory, and the gate compared the kept flights with their replays of 2026-11-05 and 06 (anew on 901acc9d: r2918 0.016 m at p95, r2944 0.000 m). With the autopilot's IMU at every sample (250 Hz, K53) the stereo set's replay parted again (r2919 0.065 m at p95, r2920 0.345) and was repaired on 2026-11-06 at five places, each named by the first field of the frame record to differ: the barometer's pressure is the mean of its last 50 readings, not a smoothing since the node's start, which the bag does not hold (r2920); the update's choice among closed tracks goes by the tracks' lengths and scattered ids, not by the order of the map's buckets (r2919); a depth frame is registered against the long-lived map by the frame thread, after the frame 0.4 s ahead of it, which waits for it, on the clock's half-second grid, not as it arrived (r2936: the filter equal over 2423 frames, the map's frame 0.03 m apart); the replay's player holds its publishers 5 s before the first message (r2938: the bag's first 0.3 s lost to the stack, the pose declared a second late); the filter's first step from the declared pose starts at the sample of the declared stamp, not at the last one to arrive (r2939 0.080 m at p95; r2941 0.000 and 0.180 from two replays of one bag). The frame record names the IMU samples of each frame (`imu_used`, `imu_digest`). On the code after them (1a3f9669) r2944 and r2945 replay to 0.000 m at the median, p95 and maximum over every pose (2260 and 2312), twice each, every field of the frame record equal; the kept bags are r2918 (lidar, 0.025 m at p95) and r2944 (cameras), `./tools/gates.sh --replay` green on both. A recorded camera flight does not hold A7's floor at a factor of 1.0 on the host of record (r2935 to r2937: 0.61, 0.80, 0.80 against 0.82 and more unrecorded) and is flown at `REAL_TIME_FACTOR=0.8`. The recorder keeps 1000 samples of the IMU, the attitude, the barometer and the magnetometer (`scripts/stack_bag_qos.yaml`; its default of ten is 40 ms of the IMU); the autopilot's raw IMU topic still reaches the bag one to three samples a flight short (`tools/bag_imu_losses.py`), the relayed copy the estimator reads whole over r2940, r2941, r2944 and r2945 (the digests equal in every frame). `tools/replay_frames.py` reads a flight's frame record against its replay's and names the first field that differs; a camera flight meant for a bag is flown as `REAL_TIME_FACTOR=0.8 RECORD_STACK_BAG=true ./tools/fly_until_valid.sh <N> 3`. An intended change to an estimator's arithmetic may move a replay off its kept flight: the bag is then flown again on the new code and replaces the kept one in the same change (r2938's bag, flown before the last repair, replayed within half a millimetre on the code after it; r2941's, 0.292 m at p95). So on 2026-12-06: the accelerometer's lever taken out of the drag's reading (K103) changes every frame's update, r2944 replayed 0.252 m at p95 from its flight on that code, and r4868, flown on it, replays within 0.023 m (0.000 at the median over 2443 poses; 0.02 m in its last minute) and is the camera set's kept bag; r2944's lies in `log/tools/replay/retired/`.

Two more simulation processes of roadmap item 36 (specification K53) ride a
flight on request. `BUDGET_RELAY=on` puts `budget_relay_node` between the
loop's producers and consumers: every output (the depth returns, the
estimator's odometry to the autopilot, the memory's delta, snapshot and
latest scan, the planner's horizon) is held until it is as old on the
simulation clock as the host of record measured it at its consumer, so a
simulator that waits for the loop hands no node a faster computer than the
vehicle has; at a real-time factor of 1.0 it changes nothing (r2456 to
r2471), and `BUDGET_RELAY=measure` records the ages without holding
(`budget_relay.csv`). `STEP_CONTROLLER=on` starts the world paused and seeded
and lets `scripts/step_controller.py` advance it `STEP_MS` (20) milliseconds
at a time, each step acknowledged by every onboard node and the pilot
(`step_controller.csv`: the waits, the runaways, the timeouts, the slowest
node, the wall speed); since 2026-11-04 the controller announces a step only
after the step's sensor outputs are out (`--sensors`, the sensors' wait in the
same record; the autopilot's stream is not waited for since 2026-12-09: a
paused world leaves the step's samples inside the autopilot until the next
step); the host cannot slow such a flight, but two flights with the same
seeds do not yet repeat (the register's row; `tools/flight_diff.py` measures how
far they part: 13.10 s and 27 m on the lidar set, r2881 and r2883; 12.98 s after the
second repair, r2884 and r2885; 12.99 s on the estimators' determinism of K62, r2902 and
r2903; 12.85 s with the planner's samples held a step, r2904 and r2905; 13.22 s with the model's
noise the IMU's alone, r2908 to r2911: the autopilot's samples then byte-equal through the rest,
`tools/imu_twins.py`, its attitude apart from its first sample; 14.58 s with the planner's
inputs held to the step and its tick after its lanes, r2914 and r2915, the first tick alike to
the fifth digit; the twins r2916 and r2917 flown on 11d8c809 with every IMU sample through the bridge read the same samples (1246 by 5 s), levelled alike (the lidar-inertial estimate byte-equal to 2.9 s) and part at 14.75 s (40 m at most): the autopilot's EKF fuses its first barometer sample at 391142 against 391093 us of its own IMU time with every sensor input equal, the batching of its own threads, and its states part from 3.14 s). Under the step controller every
sensor's noise but the IMU's is removed from the runtime models (gz-sensors' one generator across
gz-sim's parallel sensor threads), and the flight check reads the autopilot's stale barometer and
magnetometer lines as the mode's. A stepped flight runs at a third of real time,
so its window (`SMOKE_DURATION_S`, wall seconds) is set three times the
usual, and the host verdict A7, which reads the real-time factor, voids it:
such flights are flown through `tools/series2.sh` and read by hand.

The MPPI engine of a flight is chosen by `MPPI_ENGINE` (roadmap item 28,
specification K54): `cuda`, the default; `cpu`, the host engine on the same
rollout body, which flies the clear location at 256 rollouts (`MPPI_ROLLOUTS`)
with a tick of 114 ms (r2482) and exists for the build and the tests without
CUDA (`-DDRONE_CITY_NAV_ENABLE_CUDA_MPPI=OFF`), not for the acceptance; or
`vulkan`, the engine on Vulkan compute (way B), which flies both sensor sets
(r2484 to r2505: the lidar five of five, the cameras without contact) with
the population at 1.4 to 1.6 times CUDA's time, built where the loader and
`glslc` are (`DRONE_CITY_NAV_ENABLE_VULKAN_MPPI`, on in the dev image). The
unit tests `mppi_engine_parity_test` (CUDA against CPU, in the CUDA build) and
`mppi_vulkan_engine_parity_test` (Vulkan against CPU and CUDA, skipped without
a device) hold the engines to the measured spread on the same inputs;
`mppi_engine_benchmark ENGINE ROLLOUTS [TICKS]` measures the tick on each.

### Resource record

Every flight, headless or not, records what its processes consume
(`resources.csv`, `scripts/capture_process_resources.py`): once a second,
per process, CPU in cores, resident memory and threads; the container's
cgroup totals; and Gazebo's real-time factor; and every ten seconds the GPU's
utilisation and memory with the memory by process name (asking the driver
every second stalled the simulator while the stereo pair rendered: real-time
factor under 0.9 for a third of a flight's seconds). The host is described once in
`resources_host.json`. `scripts/resource_budget_evidence.py` holds the record
against two gates and reports the rest, so a change of cost is seen on the
next flight:

- the record covers at least 90 percent of the seconds between mission
  readiness and the successful result (measured 98 percent on r345);
- no onboard process (`production_mppi_node`, `obstacle_memory_3d_node`,
  `mppi_offboard_node`, `MicroXRCEAgent`) gains more than 256 MiB of
  resident memory over the flight, the last tenth against the first at the
  median of each (measured +128 MiB for the controller and +53 MiB for the
  obstacle memory on r345, both the map growing with the observed volume; a
  leak at the tick rate crosses the bound within a flight).

The onboard set includes `lidar_inertial_odometry_node` when the flight
runs it, and `thermal_core_node` on the lidar set (K49). The reported lines give each onboard process's cores at p50, p95 and most,
memory at p95 and growth, the per-second sums of the onboard processes, of
the captures and of the simulator with the harness, the GPU figures and the
real-time factor. [resource_budget.md](resource_budget.md) reads them.

The same check reads what every consumer of a transport hop measured of its
deliveries (`transport_latency_ros.hpp`: the middleware's receive timestamp
against the source timestamp the publisher's middleware set): the
controller's two hops from its summary, the obstacle memory's from its
alignment report and the offboard node's from its applied-horizon report,
each as p50, p95 and maximum. One gate: the obstacle memory's snapshots and
deltas reach the controller within 2.5 ms at p95 (measured 0.25 to 0.32 ms,
1.24 under a foreign build on the host). From the tick line it also splits
the observation age at the median into the memory's scan-to-publication
time, the delivery and the wait for the tick (measured 184 to 200 ms at p50
at the 10 Hz transport: 114 to 136, 0.16 and 48 to 56).

### A slowed flight

`REAL_TIME_FACTOR` below 1 slows the simulator and the onboard loop together
(specification K24, K25). What the check reads on the simulation clock means
what it meant: the mean flight speed, the true position at the goal, the
ages of observations, poses and the ESDF, the route availability and the
holds, the estimators' publication rates (per second of simulation: a
lidar-inertial flight at 0.5 publishes 10 poses a simulated second and 5 a
wall second, and the 5 Hz floor is asked of the first). What it reads on the
wall clock measures the host and is shorter in flight by the factor: the
production tick's wall time (`MAXIMUM_TICK_TOTAL_P50_MS`, the share of ticks
past 20 ms), the planner's p95 against its 150 ms budget, the transport
deliveries. At 0.5 a 22 ms tick is 11 ms of flight and 2 percent of the
ticks pass 20 ms of simulation against 67 to 71 at 1.0 (r1088 against r1073
to r1077). So those lines of a slowed flight are compared with flights at
the same factor and never with a series at 1.0, and a change is accepted at
1.0 (A1). The host's verdict (`tools/host_verdict.py`) is read against the
factor asked for: 0.82 or 0.97 of it at the median.

Every flight's estimator also reports how old its poses were when they left
for the autopilot (`pose_age_max_ms` in its health line, the oldest of each
second). The verdict voids a flight whose 95th percentile passes 300 ms: a
host can hold the simulator at real time and starve the estimator (r1053,
r1066: 0.7 to 1.3 s). On a quiet host it is 64 ms on the stereo set and 96
ms on the lidar (r1096, r1097).

A recorded flight (`tools/record_flight.sh`) is such a slowed flight, at 0.6,
with the Gazebo window and RViz open; its mission check and its verdict are
the ordinary ones. Its recorder (`scripts/record_flight_video.py`) refuses a
recording whose window redrew fewer than half its frames in more than 2
percent of the seconds, whose half showed fewer than six different frames a
second at the median while the vehicle moved, whose length is off the
flight's simulation time by more than a second, that shows a frame further
than half a second from its moment of the flight (each frame of the
recording is the last the window drew at or before its moment on the
simulation clock, so an unevenly held simulator plays second for second),
or that is shorter than a minute.

### A hurried flight

`REAL_TIME_FACTOR` above 1 (roadmap item 38, K25) hurries the simulator and
the onboard loop together: the stack gets a computer slower than the
vehicle's by the factor, so the tick's 20 ms and the planner's 150 ms are
met in less wall time. The check names it (`NOTE: real-time factor … above
1 (K25): a stress flight`), the host verdict and the watchdog read their
floors from the factor, and the flight counts for regression and
exploration, never for the acceptance's figures. On the development host
the lidar set holds 1.5 (r2796 to r2800: five of five, 2.220 m/s on the
simulation clock against 2.323 at 1.0, the flights 90 to 124 s of wall clock
against 137 to 182) and, since 2026-11-24, 2.0 (r4184 to r4186: three of
three without contact, 1.918 to 2.017 m/s on the simulation clock, the
planner renewing its horizon every 54 ms at the median against 27 ms at
1.0). Before that it broke at 2.0 (r2769, r4181, r4182): the autopilot's
clock ran twice as fast as the monotonic receipts its status was admitted
against (specification K24), and the planner fell silent for seconds. The
stereo set holds no factor above 1, sitting at A7's floor at 1.0 already.
A load flight is read for the law of a slow computer by
`tools/renewal_promise.py` (specification K89).

### The survey

`MISSION_TYPE=survey` (`make sim-urban-survey-headless`, roadmap item 34)
has no goal to reach: `validate_survey` asks that the survey ended with no
frontier left in the volume's reachable component (`SURVEY_DONE`), or by the
battery's return (a NOTE, K32); that the vehicle came home and the monitor
reported it (`MISSION_RESULT success=true reason='survey_home'`); the
landing and the disarm; and the coverage: of the truth's flyable cells
inside the volume that the body reaches from the flown true path, the share
the memory's last snapshot observed (`scripts/survey_coverage.py`; the
snapshot is the volume, `RAW_SNAPSHOT_BOUNDS_M`), against
`SURVEY_COVERAGE_MINIMUM`. The truth is flooded as the survey node floods:
in the volume and 40 m round it, in the scenario's band of heights, in the
SDF frame of a world whose map frame is moved (the held-out worlds); flooded
inside the volume alone, a vehicle that never left one hall made the hall
the whole component and the coverage read 100 % by construction (r2810:
0.76 by the rule). The line also gives the share within the sensor's reach
of the path (6.4 m on the stereo set, 35 m on the lidar), and counts the
metres flown and the frontier cells and clusters left. Every goal
acknowledged along the way is held to the truth as any goal is. The mean
flight speed is printed as a NOTE: R3 is the flight to a goal's.

### The inspection

A flight ordered as an inspection (`INSPECTION_MISSION=true` among the
manifest's effective overrides; roadmap item 47) is judged as one
(`validate_inspection`): its passes were flown (`INSPECTION_DONE`), the
vehicle came home and the monitor reported it (`MISSION_RESULT success=true
reason='survey_home'`), the landing and the disarm, and the contact, the
tree and the manifest as in every flight. It is no flight to a goal: the
check that the vehicle reached its goal rather than returned home is not
made, and the mean flight speed is a NOTE, since the vehicle rests at every
frame. What the inspection achieved is R11's, read against the truth by
`tools/inspection_coverage.py` ([missions.md](missions.md)).
`tools/recheck_flight.sh RUN...` runs the check again on a kept run, as the
check stands now.

The survey's map (roadmap item 11) has its own tests, `scripts/tests/test_survey_map.py`: the artifact holds
the snapshot's occupied cells in the stack's static format, and the check against a truth grid passes a map
true to its world, counts a wall laid twice as a displaced sheet and fails a map that misses a wall by the
flown path (the check is the host's: SciPy). The map as the memory's first content (K71) is `ObstacleMemory3D.AnEarlierFlightsMapIsTheFirstContentAndTheScansDecide`; the stereo memory's free rays (K72) `AFreeRayEndsAtASurfaceTheMemoryHolds`; the survey's division and pockets (K59) `AFrontierWiderThanTheSensorsReachIsLookedAtInParts` and `APocketOfUnknownSmallerThanTheBodyIsNoFrontier`; the column under a descent (K69) `TheColumnUnderADescentReportsTheFloor` and `ADescentIsBoundByTheColumnUnderIt`; the bound on a degenerate axis (K70) `ACorridorLongerThanTheImuCarriesEndsTheHealth`. A memory built again from a flight's bag on the checked-out code (`tools/replay_memory.sh`) is read layer by layer with `tools/memory_layers.py`.

### Localization profile

`validate_localization_profile` (`scripts/headless_runtime_evidence.py`)
reads the profile from the runtime manifest. On `lidar_inertial` it fails
the flight unless the autopilot log shows `EKF2_GPS_CTRL 0`, `EKF2_MAG_TYPE
5`, `EKF2_EV_CTRL 11` and `EKF2_HGT_REF 3`, the ROS log has no
`simulation_heading_source_node`, and the estimator published its odometry
at 5 Hz or more between mission readiness and the result (measured 10.4 to
10.5 Hz). It then reports the estimator's health over the flight, from the
node's once-a-second line: the matched share, the registration residual and
the weakest-axis information at p50 with their worst, and the scans that
left the autopilot without an estimate; any such scan fails the flight
(measured 0 of 1300 to 1700 on every accepted flight, matched share 0.88
to 0.91 at p50, residual 0.047 to 0.050 m). On `visual_inertial` the same four autopilot parameters, the absence of the
simulation heading source and of the lidar-inertial node, and a non-zero count
of poses sent to the autopilot are what prove the profile; the estimator's
health (features, residual, least certain velocity direction, frame cost, IMU
gaps, frames without a healthy estimate) and its error against the true pose
(`vio_estimate.csv`: cross-track, along-track, the error at the end of the
flight and the most it grew over 100 m of path) are notes on it and on
`visual_inertial_shadow`. The other profiles report their
name and gate nothing; a manifest without a profile is read as
`lidar_inertial`, the default. [localization.md](localization.md) describes the
estimator and the profiles.

On `hybrid` the check is `visual_inertial`'s and then the trust in the
satellite signal (`scripts/gnss_trust_evidence.py`): the readings' percentiles
over the flight, the fixes fused and every change of the trust with its
reason; with `GNSS_FAULTS` set it reads each fault's window from the relay's
record (the airborne moment from its log, the simulation clock against the
wall from the true pose's record) and fails the flight unless the trust is
lost within 2 s of the fault's start and not back before its end (never after
the offset `return_offset` leaves), naming as notes the two returns the law
allows — a velocity lie under the gate while the vehicle moves under 1 m/s,
and an offset the estimator's own drift since the outage could explain;
every goal of such a flight is judged within the estimator's published
uncertainty, two sigma, plus the capture radius, as the goal in the void is.
`scripts/tests/test_hybrid_profile.py` holds the gates to their measurement
and the checks to synthetic records; `gnss_trust_test` the law (the window,
each gate, the return, the outage, the drift allowance) and
`visual_inertial_odometry_test` the fused fix's pull with the window's
inflation; `stereo_map_registration_test` the registration against the
estimator's own map (a room, a frame turned and shifted read and converged
to, the measuring mode moving nothing, the freshly laid map silent), and
`MAP_REGISTRATION=measure` reaching the estimator's parameter; `visual_inertial_odometry_test`
the barometer bounding a height walking on a biased accelerometer (K58);
`mission_waypoint_sequence_test` the last capture reporting itself again (K30).

## Adding Tests

Use:

- `drone_city_nav/tests/` for C++ unit tests;
- `scripts/tests/` for Python script/contract tests.

Add tests near the feature being changed. For shared serialization,
configuration, planner, or control contracts, add direct tests rather than only
relying on integration behavior.

Private runtime tests link the narrowest owning target. The navigation
dependency contract additionally verifies disjoint source manifests,
target-specific include roots, transitive local-header bans, and the ROS-only
component boundary. Do not replace executable orchestration coverage with a
Python test that depends on C++ expression order.

## Before Commit

The whole gate green (specification A5; [`CONTRIBUTING.md`](../CONTRIBUTING.md)
has the workflow, the flights and what a change records):

1. `make format` on the changed C++ files.
2. `make build`, `make test`, `make test-scripts`, `make quality`
   (`./tools/gates.sh` runs all five from the host).
3. Confirm `git status --short` contains only intended changes.

Generated logs, bags, build outputs, and `.agent-io` transport files must not
be committed.
