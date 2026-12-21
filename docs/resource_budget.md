# Resource Budget

What the processes of one flight consume, measured on the flight itself, and
what that does and does not say about the computer the stack would fly on.
Every headless flight records it (`resources.csv` and `resources_host.json`
in the run directory, `scripts/capture_process_resources.py`), and the
mission check reads the record (`scripts/resource_budget_evidence.py`); see
[testing.md](testing.md). The figures here are from r345, the first recorded
flight, on the urban point-to-point mission
(`make sim-urban-point-to-point-headless`): 392.8 m in 142 s at 2.763 m/s,
no crash, tick 23.4 ms at p50 and 36.9 ms at p95, planner search 150 ms at
p50 and 161 ms at p95, the same flight the rest of the documentation measures
([performance.md](performance.md)). One flight is one sample; the record
exists so that every flight adds one.

## Host

| | |
|---|---|
| CPU | AMD Ryzen 9 5900HX, 8 cores / 16 threads |
| Memory | 30 GiB |
| GPU | NVIDIA GeForce RTX 3060 Laptop, 6 GiB, driver 580.126.09, CUDA 12.6 |
| Kernel | Linux 6.17 |
| Container | `drone-gazebo-dev:latest`, Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, PX4 v1.17 SITL |
| Simulation | real-time factor 1.00 at p50 and at least, so the timings are real time |

## Processes

CPU is in cores (1.00 is one core fully busy), sampled once a second over
the flight from mission readiness to the result; memory is resident set
size; growth is the last tenth of the flight against the first, at the
median of each.

Onboard: what flies on the aircraft. PX4 lives on the flight controller, so
the simulated PX4 is not in this set; the simulator and the harness do not
exist there.

| Process | Cores p50 | Cores p95 | Cores max | RSS p95 | Growth | Threads | GPU memory |
|---|---|---|---|---|---|---|---|
| `production_mppi_node` | 1.81 | 2.38 | 2.57 | 592 MiB | +128 MiB | 33 | 206 MiB |
| `obstacle_memory_3d_node` | 0.83 | 1.08 | 1.10 | 135 MiB | +53 MiB | 19 | |
| `lidar_inertial_odometry_node` (lidar-inertial profile only, r405 and r418) | 0.52 to 0.54 | 0.80 to 0.84 | 0.92 to 1.01 | 59 MiB | +2 to +3 MiB | 16 | On the flight's core set (A4) and with the level and the height priors of K45 (2026-10-25): 0.21 to 0.26 cores p50 and 0.32 to 0.42 p95 over the ten acceptance flights r2156 to r2172 (mean p50 0.230) against 0.21 to 0.25 and 0.34 to 0.40 over the five base flights r2080 to r2084 (mean 0.224) before them; the registration 17.4 to 21.5 ms p50 (mean 19.3) against 17.1 to 21.9 (mean 19.1), `tools/lio/lio_cost.py` and `tools/process_cores.py`. |
| `mppi_offboard_node` | 0.04 | 0.05 | 0.05 | 44 MiB | 0 | 16 | |
| `MicroXRCEAgent` | 0.03 | 0.04 | 0.05 | 28 MiB | 0 | 53 | |
| **Onboard together** | **2.73** | **3.36** | | **798 MiB** | | | **206 MiB** |

On the stereo profile (r506, lidar absent, `gnss` localization) the depth node
joins the set and the memory integrates a third of the lidar's volume:

| Process | Cores p50 | Cores p95 | Cores max | RSS p95 | Threads |
|---|---|---|---|---|---|
| `production_mppi_node` | 1.65 | 2.48 | 2.81 | 566 MiB | 33 |
| `stereo_depth_node` (semi-global matching on two threads, 7.5 Hz) | 1.41 | 1.65 | 1.77 | 93 MiB | 18 |
| `obstacle_memory_3d_node` | 0.58 | 0.79 | 0.90 | 112 MiB | 19 |
| `mppi_offboard_node` | 0.05 | 0.06 | 0.07 | 45 MiB | 16 |
| `MicroXRCEAgent` | 0.04 | 0.05 | 0.06 | 28 MiB | 53 |

With the visual-inertial estimator hosted in the same process (roadmap item
16, r576: no lidar, no GNSS) `gazebo_stereo_depth_node` uses 2.26 cores at
p50, 2.43 at p95 and 2.57 at most, 215 MiB and 27 threads: the simulated
pair's image source, the matcher and the estimator, whose share is 0.53 core
(a frame costs it 44 to 60 ms at the median, 72 to 82 ms at most, 7.5 times a
second). The onboard processes together then use 4.89 cores at p50, 5.69 at
p95, and 945 MiB.

About 3.7 cores together at p50 against the lidar profile's 2.73: the matcher
is the difference, and on an onboard computer it belongs to a GPU or a depth
accelerator the workstation's container does not have (OpenCV there is built
without CUDA). The image bridge (0.10 cores) is the simulator's. The mission
check counts `stereo_depth_node` onboard since 2026-09-19; the flights before
it left its 1.4 cores with the simulator.

The two growths are the map: the obstacle memory and the controller's copy
of the raw occupancy grow with the volume the flight observes. The mission
check bounds an onboard process at 256 MiB of growth per flight, twice the
controller's figure; a leak at the tick rate crosses that fast (5392 ticks
losing 50 KiB each are 263 MiB).

Simulator and harness, for the record of what the workstation carries
besides the stack:

| Process | Cores p50 | Cores p95 | RSS p95 |
|---|---|---|---|
| Gazebo server (`ruby`, GPU lidar 360 x 181 at 10 Hz) | 0.59 | 0.61 | 1640 MiB |
| `px4` (SITL) | 0.19 | 0.20 | 20 MiB |
| `parameter_bridge`, heading source, mission monitor, crash node, visualization | 0.16 | 0.20 | 229 MiB |
| captures (setpoints, true pose, raw snapshots, resources) | 0.14 | 1.12 | 222 MiB |
| **Container as a whole (cgroup)** | **3.97 mean** | | **3031 MiB** |

The captures' p95 is the raw-snapshot capture writing a snapshot; the
resource capture itself is 0.02 cores and 31 MiB.

GPU: 42 percent utilisation at p50 and 51 at p95 of the RTX 3060 Laptop,
466 MiB of memory in use, 206 MiB of it the controller's. The controller
simulates its 8192 rollouts in 6.4 ms at p50 and 8.1 at p95 of GPU time
inside a controller step of 11.2 ms at p50; the rest of the GPU's time is
the simulated lidar's rendering, which does not fly.

### The Lidar Set With The Camera Block (Specification K129)

In the worlds with tunnels the lidar set flies with the camera block mounted since 2026-12-20: the stereo pair's
estimator runs beside the lidar-inertial one and gives it the velocity along an axis the scans do not observe.
Measured on the finals world (r5626 and r5628, `5e738f59`, a real-time factor of 0.35; a process's cores over the
factor, so of a simulated second): the stereo process 3.06 to 3.12 cores at the median and 3.55 to 3.71 at the
95th percentile, the lidar-inertial node 0.31 / 0.49 (0.30 / 0.45 without the source, r5455). Of the stereo
process's cores the estimator's own tracker and filter are 0.48 at the median and 0.64 at the 95th percentile
(61 and 77 ms of tracking and 3 and 8 ms of filter a frame at 7.5 frames a second: the replay's clocks on r5624
and r5625); the rest is the depth matcher, which nothing reads on this set (the technical debt). On the
development host the finals world renders at 0.4 with the whole block and the 3D lidar, so these flights are
flown at 0.35 (`tools/world_series.sh`, the set `axis`).

## Transport

Every consumer of a ROS transport hop measures the delivery of each message
it receives, the middleware's receive timestamp against the source timestamp
the publisher's middleware set (`transport_latency_ros.hpp`); the mission
check reports the four hops and bounds the memory hop at 2.5 ms at p95
([testing.md](testing.md)). Measured on r346 (2 Hz memory transport) and the
r352 to r356 series (10 Hz):

| Hop | Message | Rate | Delivery p50 | p95 | max |
|---|---|---|---|---|---|
| Gazebo bridge to obstacle memory | `PointCloud2`, 63 700 returns | 10 Hz | 0.74 to 0.81 ms | 1.0 to 1.2 | 2.8 |
| obstacle memory to controller | `RawObstacleSnapshot3D` / `Delta3D` | 2 then 10 Hz | 0.15 to 0.16 ms | 0.25 to 0.32 | 11.6 |
| obstacle memory to controller | `LatestSensorObstacleScan` | 10 Hz | 1.3 ms | 1.5 to 1.8 | 4.2 |
| controller to offboard | `MppiTrajectoryHorizon` | 50 Hz | 0.06 to 0.08 ms | 0.10 to 0.14 | 1.0 |

The transport is not where the observation age comes from. The age the
planning tick sees on its obstacle memory splits, at the median, into the
time the memory takes from a scan's stamp to the publication of the update
that carries it, the delivery, and how long the delivered update has waited
for the tick, which is half the publication period:

| Memory transport | Observation age p50 | p95 | Scan to publication | Delivery | Waiting for the tick | Controller cores p50 | Memory cores p50 | Tick p50 |
|---|---|---|---|---|---|---|---|---|
| 2 Hz (r346) | 404 ms | 636 | 132 ms | 0.15 ms | 248 ms | 1.68 | 0.83 | 23.1 ms |
| 5 Hz (r348, r349) | 252 to 256 | 359 to 362 | 136 to 140 | 0.15 | 92 to 98 | 1.95 to 1.99 | 0.81 to 0.84 | 23.9 to 24.1 |
| 10 Hz (r350 to r356) | 184 to 200 | 252 to 274 | 114 to 136 | 0.16 | 48 to 56 | 1.93 to 2.32 | 0.83 to 1.04 | 24.1 to 25.0 |

The braking contract charges 600 ms of evidence age; at 2 Hz the p95 sat
above it. The memory now transports at the scan rate
(`obstacle_memory_3d_transport_rate_hz: 10.0`): the controller pays about
0.3 cores to ingest five times the updates and nothing more for ten, the
memory node is unchanged, and the tick grows by about a millisecond at
p50. What remains of the age is the memory's own scan-to-publication time,
the alignment wait and the integration, which no transport rate touches.
r347 flew under a foreign compiler build on the host and is excluded: its
sensor evidence age reached 2240 ms and its deliveries doubled.

Onboard, over the r352 to r356 series at 10 Hz: 3.03 to 3.43 cores at p50
and 3.85 to 4.14 at p95, 744 to 830 MiB; the r345 figures above are the
2 Hz baseline.

## Onboard Computer Class

What the measurements do not exclude, and what they cannot say.

The CUDA controller ties the stack to NVIDIA. That makes the Jetson Orin
family (Orin Nano, Orin NX, AGX Orin) the class of drone computer the
measurements do not exclude; the ModalAI VOXL 2, the Qualcomm RB5 and x86
modules without an NVIDIA GPU cannot run the MPPI as written. What a backend
without CUDA would take, and why a CPU cannot carry the rollouts, is roadmap
item 28.

Within that class, measured: 2.73 cores at p50 and 3.36 at p95, 798 MiB of
resident memory and 206 MiB of GPU memory. Every Orin module has at least
six cores and 8 GiB of memory shared between CPU and GPU, so the sizes fit.
The rates are where the assumptions begin, and each is an assumption, not a
measurement:

- Assumption: an Orin CPU core (Cortex-A78AE, up to 2.2 GHz) does less per
  second than a Zen 3 core at up to 4.6 GHz. The 3.36 cores at p95 become
  more cores of an Orin, and the two heavy processes are each one main
  thread with workers, so the per-core rate matters, not only the count.
  The persistent planner already spends its whole 150 ms budget on this
  host; on a slower core it returns a worse route inside the same budget,
  not a later one, and the budget itself is the parameter to revisit.
- Assumption: the Orin GPUs are smaller than the RTX 3060 Laptop (1024 CUDA
  cores on Orin NX and the 8 GiB Orin Nano, 2048 on AGX Orin, against 3840,
  per NVIDIA's published module specifications; the Orin NX 16GB does 1.9
  to 2.4 TFLOPS in FP32 against the RTX 3060 Laptop's about 11), so the
  6.4 ms of rollout time grows, to 30 to 40 ms by that ratio. The 20 ms
  tick deadline bounds it, and the lever is the
  rollout count (8192, `rollouts` in `config/urban_mvp.yaml`), which the
  controller reads at start; fewer rollouts is a worse local optimum, and
  how much worse is not measured.
- Assumption: the simulated lidar is a dense 360 x 181 sphere at 10 Hz,
  651 thousand returns a second. A real sensor's rate and pattern set the
  obstacle memory's 0.83 cores and the raw sweeps' cost, up or down, and
  the guaranteed detection range the braking contract rests on
  ([navigation_pipeline.md](navigation_pipeline.md)).

The lidar-inertial estimator (roadmap item 13, [localization.md](localization.md))
is not in r345's figures, which flew on GNSS; on the `lidar_inertial`
profile it adds 0.5 cores at p50, 0.8 at p95 and 59 MiB, and the onboard set
reads 3.5 to 3.8 cores at p50 and 4.4 to 4.7 at p95, 810 to 880 MiB at p95
(r405 to r434). Not in these figures at all: the sensor driver and the
flight controller link. On the clear flights of v0.6.0 (2026-10-24) the onboard set reads 4.3 to
4.6 cores at p50 and 5.2 to 5.5 at p95 on the stereo set (r2066 to r2070;
the depth node 2.2 to 2.4, the controller 1.5 to 1.6, the memory 0.45) and
3.4 to 3.8 at p50, 4.4 to 4.7 at p95 on the lidar (r2080 to r2084; the
controller 1.8 to 2.0, the memory 1.2 to 1.4, the estimator 0.2); the GPU
at 34 to 39 percent. The mission monitor, outside the set, takes 1.03 to
1.04 cores on every flight (technical_debt.md). Since 2026-10-25 the series
fly on a core set of the host, `0-13` (specification A4): the cost by
process on it is the base's (r2097 to r2106), and seven physical cores hold
the camera flight's real-time factor at 0.88 to 0.99 where six held it in
five of six attempts. What this means for each
computer, and the levers, are in [hardware_builds.md](hardware_builds.md),
"The Compute Gap, Measured". Nothing here was run on an
Orin: there is no arm64 build, and the only confirmation is a recorded
flight on the device itself. The builds a vehicle could take, with
their prices, are in [hardware_builds.md](hardware_builds.md).

## The Thermal Core

The detector core of roadmap item 18 stage 3 (specification K39), 160 x 120
at 9 Hz, is 173 thousand pixels a second, one percent of the stereo pair's
18.4 million; its reading is a median and a count over the frame, nothing
the budget above notices.
