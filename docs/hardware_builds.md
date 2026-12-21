# Hardware Builds

A registry of the hardware a real vehicle for this stack could be built from:
the onboard computer, the perception sensors, the autopilot and the airframe,
each with whether it fits the stack and why, and what it costs. It is a sizing
exercise before roadmap item 27's later blocks, not a bill of materials:
nothing here has been bought or flown, and nothing of the stack has run on any
of it. What the stack needs is taken from its measurements in the simulator
([resource_budget.md](resource_budget.md), [camera_perception.md](camera_perception.md),
[localization.md](localization.md)); where a component's fit rests on an
assumption, the entry says so.

Prices are the ones found on 2026-10-13, in US dollars unless stated, with
their source; they move (NVIDIA raised every Jetson price by up to 101 percent
in July 2026) and are an order of magnitude, not a quote.

The stereo cameras read again by the owner on 2026-11-23 (the makers' and
distributors' pages, without delivery and duties; not read again by an
agent but for the OAK-D Pro W, $529 at Luxonis on 2026-11-28): the Orbbec
Gemini 335L $359 (95 mm, 90 x 65 degrees of depth, global shutter, an IMU to
1 kHz, USB-C, active infrared stereo at 850 nm), the OAK-D Pro W $529 ($449
on 2026-10-13), the Arducam OV9281 kit $164.99 (out of stock at RobotShop),
the ZED X with its capture card $978 (120 mm, GMSL2, a Jetson only). For
recordings on a bench with a laptop (roadmap item 51) the Gemini 335L is the
cheapest with everything at once: USB, an IMU, a global shutter, the
RealSense D455's baseline with a taller field. For the simulated geometry in
flight the Arducam pair on a 0.20 m bar stays the choice (no IMU, CSI: a
Jetson, with 120 degree M12 lenses bought apart; its support of the Orin is
named in the product's title alone and is to be checked before a purchase).
The ZED 2i has a rolling shutter and is out.

## What The Stack Asks Of The Hardware

| Need | Measured or modelled in the simulator | What it rules in or out |
|---|---|---|
| CUDA | The MPPI controller simulates 8192 rollouts on the GPU, 6.4 ms at p50 on an RTX 3060 Laptop (3840 CUDA cores) inside a 20 ms tick | An NVIDIA GPU onboard; anything without one cannot run the controller as written |
| CPU | The lidar profile's onboard processes 3.5 to 3.8 cores at p50, 4.4 to 4.7 at p95 of a Zen 3 core at up to 4.6 GHz (r405 to r434); the camera profile 4.9 at p50 and 5.7 at p95, 1.4 to 2.3 of them the stereo depth node's matching at 7.5 Hz (r576) | At least eight cores of the Jetson class, or the stereo matching moved off the CPU (to the camera, or to the GPU: roadmap item 26) |
| Memory | 0.8 to 0.95 GiB resident and 0.2 GiB of GPU memory | Any Jetson Orin module; 16 GiB leaves room for logs and a bag |
| Stereo pair | 1280 x 960, a 120 degree lens, a 0.20 m baseline, 7.5 Hz, global shutter; confident depth to 8.6 m, the braking contract takes 6.4 m (specification K9, K33) | The baseline and the lens set the top speed (the table in [camera_perception.md](camera_perception.md)): a shorter baseline sees less far and the vehicle flies slower |
| Time-of-flight ring | Six units (front, back, left, right, up, down), 8 x 8 zones over 45 x 45 degrees, up to 4 m (2.8 m used), 15 Hz | ST's VL53L5CX class; the blind descent's reflex (K19) and the landing on the floor below (K30) read it |
| 3D lidar (the lidar profile) | A full sphere, 360 x 181 at 10 Hz, 651 thousand points a second, no motion during a sweep; detection guaranteed to 14 m | Real lidars cover less of the sphere and sweep over time: the obstacle memory gets fewer points and the estimator needs motion compensation |
| IMU | The autopilot's, over uXRCE-DDS, about 110 Hz in SITL; the frames' 4 ms offset fitted in the simulator | Any PX4 autopilot; the time synchronisation is roadmap item 27 block 4 |
| Light | A wide spot light carried by the vehicle; its charge reported as a battery (K11); judged by what the frames see (K12) | A flood LED with a driver the computer can switch and read |
| Thermal camera (roadmap items 18 stage 3 and 32) | In the simulator one core on the stereo set's camera link, the FLIR Lepton 3.5 class (160 x 120, 57 degrees, 9 Hz, 16 bits in hundredths of a kelvin, up to 650 K), read for a heat source (K49: four pixels at 30 K over the frame's median; the world's surfaces carry temperatures as tags, a source its own); the thermal pair of the exploration (Boson+ 640 class, 640 x 512, 95 degrees, 0.20 m baseline) stays on the smoke rig alone. Taken off on 2026-10-17 (F4, R6: it decided nothing), back on 2026-10-26 with its decision (roadmap item 32) | In the camera builds C1 and C2 as the detector: FLIR Lepton 3.5 (160 x 120, 57 degrees, 9 Hz, $164 at GroupGets [26], a gram, 150 mW, a VSYNC line); a Chinese 256 x 192 module (about 300 USD, 25 Hz, no sync) is the alternative. Thermal stereo in a build someone would assemble is a pair of Chinese 640 x 512 OEM cores (1 000 to 1 600 USD, a sync line on a quote); Boson 320 (about 3 100 the pair) and Boson+ 640 (7 000 to 8 000) are the simulator's reference, not a build. Every core's flat-field shutter must be schedulable from the computer. |
| Autopilot and airframe | PX4 with uXRCE-DDS, offboard mode under the pilot's authority (K29); the vehicle model is the x500 (accelerations, lags, rotor drag fitted to it) | A Pixhawk-class autopilot; the X500 V2 airframe keeps the fitted model closest |

## Onboard Computers

| Computer | CPU, GPU, memory | Price | Fits | Why |
|---|---|---|---|---|
| NVIDIA Jetson Orin NX 16GB | 8 Arm Cortex-A78AE at 2.0 GHz, 1024 CUDA cores, 16 GiB | $999 the module (1 000 units; $599 before July 2026) [1] | **Yes, the baseline** | The CUDA controller runs; eight cores against 3.4 to 5.7 Zen 3 cores at p95 is the assumption to measure first: an A78AE core does less per second, and the persistent planner already spends its whole 150 ms budget on the development host, so on the Orin it returns a worse route in the same time. The GPU has a quarter of the RTX 3060's cores: the rollouts may have to be cut (`rollouts`), not measured |
| NVIDIA Jetson Orin NX 8GB | 6 cores at 2.0 GHz, 1024 CUDA cores, 8 GiB | $649 the module ($399 before) [1] | Marginal | Two cores fewer than the 16GB; the camera profile with the CPU matcher does not fit; the lidar profile perhaps, measured |
| NVIDIA Jetson Orin Nano 8GB | 6 cores at up to 1.7 GHz, 1024 CUDA cores, 8 GiB | $399 the module ($299 before) [1]; the Super developer kit $399 ($249 before) [2] | Bench only | Six slower cores against the stack's 3.4 to 5.7 Zen 3 cores at p95; the cheapest way to build for arm64 and run the stack on recorded data and on a bench (roadmap item 27's first steps) |
| NVIDIA Jetson AGX Orin 32GB / 64GB | 8 / 12 cores at 2.2 GHz, 1792 / 2048 CUDA cores, 32 / 64 GiB | $1 799 the 32GB module ($899 before) [2] | Compute yes, airframe no | The margin the NX lacks; 15 to 60 W and a larger heatsink and carrier push a 500 mm quadcopter to its payload; a larger airframe |
| NVIDIA Jetson AGX Thor | Blackwell GPU | $5 499 the developer kit [2] | No | Out of proportion to the stack's measured need and to the airframe |
| ModalAI VOXL 2 | Qualcomm QRB5165, 8 cores up to 3.09 GHz, 8 GiB, PX4 on board, 16 g | $1 249.99 [3] | Perhaps | No CUDA, but the MPPI runs on Vulkan since 2026-10-30 (roadmap item 28 way B: parity with CUDA, ten flights on the RTX 3060; the Adreno 650's rollout count unmeasured); otherwise the most integrated option (autopilot and computer in one, very light) |
| Raspberry Pi 5 | 4 Cortex-A76, no CUDA | not priced | No | No CUDA, four cores |
| An x86 board with a discrete NVIDIA GPU | the development host's class | not priced | No | Fits the compute, not a 500 mm quadcopter's mass and power |

An Orin NX module needs a carrier board (interfaces, the camera connectors,
the cooling): Seeed's A603 is listed at €165 to $309 [19]; a whole box with
the module, the carrier and a case (Seeed reComputer J4012) at $899, a price
likely from before July 2026 [20]. A carrier made for a drone is AVerMedia's
D137 "Lynx" (found on 2026-11-20, [27]): the Orin NX or Orin Nano stacked on
it, 90 x 56 x 30.7 mm with the module, 80 g in its specification table and
50 g in its description, an XT30 input of 12 to 48 V (50 V in the
description) that takes a flight battery's voltage without a converter of
its own (a 4S pack's 12.0 to 16.8 V is inside it), two 4-lane MIPI CSI-2
inputs on 22-pin connectors and GMSL cameras, two gigabit Ethernet ports, a
CAN port and four UARTs for the autopilot's link, three USB 3.2 ports, an
M.2 2230 slot for NVMe, -10 to 60 degrees; not priced on its page (a quote
is asked for). Against the A603: the battery's voltage taken directly and
the size and mass of a board meant to fly; the price unknown, and nothing of
it measured here.

**Measured on 2026-10-26 (roadmap item 28 step 1, specification K48):** the
flight needs 2048 rollouts on the stereo set by the rule of K48 (the speed
and the arrival hold to 1024, 1.418 against 1.390 m/s over five clear
flights each, and the clearance clause fails at 1024 by one flight in
five) and keeps 8192 on the lidar by the same rule (the speed holds to
2048, 2.375 m/s, and the clearance clause fails at every lower count by one
or two flights in five), with the MPPI tick at 22.6 and 25.1 ms p50 on the
RTX 3060 Laptop at those counts. By the GPU's ratio
already in item 28 (the 3060's about 11 TFLOPS against the Orin NX's 1.9 to
2.4 and the Orin Nano Super's 2.1, from its 1024 CUDA cores at 1020 MHz
[25]), the 6.4 ms the 3060 spends on 8192 rollouts become 30 to 40 ms on an
Orin at 8192 and about 8 to 10 ms at 2048: the stereo set's count fits an
Orin's GPU inside the tick, the lidar's 8192 does not by the rule as
written, though its speed held at 2048. The numbers are encouraging for the
bench board B on the stereo set, the base product, and not yet for the
lidar set. The onboard build exists since 2026-10-25 (roadmap item 27
block 2: amd64 on CUDA 13 without Gazebo, the package and its 154 unit
tests; arm64 under emulation, the package and 140 of 142 unit tests, the
two left assuming the development host's speed, no x86 dependency found).

### The Compute Gap, Measured (2026-10-24)

The owner's question of 2026-10-24: which computers fit by compute alone,
which the stack nearly fits, by how much it misses, and what could close
the gap. The figures are the clear flights of v0.6.0 on this host (Zen 3 at
up to 4.6 GHz, RTX 3060 Laptop), the onboard set as the mission check counts
it (`scripts/resource_budget_evidence.py`: the controller, the obstacle
memory, the depth node, the lidar-inertial estimator, the offboard node and
the DDS agent), cores at the median and the 95th percentile over five
flights a profile:

| Profile | Onboard set p50 | p95 | The heavy processes at p50 | GPU |
|---|---|---|---|---|
| Stereo set (r2066 to r2070) | 4.3 to 4.6 | 5.2 to 5.5 | depth node 2.2 to 2.4 (the matcher and the estimator), controller 1.5 to 1.6, memory 0.45 | 34 percent, 8192 rollouts in 6.4 ms of a 20 ms tick |
| 3D lidar (r2080 to r2084) | 3.4 to 3.8 | 4.4 to 4.7 | controller 1.8 to 2.0, memory 1.2 to 1.4 (651 thousand points a second), estimator 0.2 | 39 percent |

Outside that set the mission monitor (`mission_monitor_node`) takes 1.03 to
1.04 cores steadily on every flight, though its timers run every 5 and 10 s;
it carries item 19's proof, which is the vehicle's decision, so part of it
is onboard logic, and its cost is unexplained
([technical_debt.md](technical_debt.md)). The planning tick already runs
24.6 ms at p50 against its 20 ms deadline on this host (80 percent of the
ticks over it).

The conversion to an Orin is the registry's assumption, not a measurement
(resource_budget.md): a Cortex-A78AE core at 2.0 GHz does about half of a
Zen 3 core, so the onboard set is about 7 to 9 A78 cores on the stereo set
and 7 to 8 on the lidar at p50, 10 to 11 and 9 at p95; the mission monitor,
if it flies, adds two more. Roadmap item 28 step 1 (the series at fewer
rollouts and the onboard budget emulated on a core set of the Orin's class)
replaces the assumption with a measurement.

| Computer | By compute | The gap |
|---|---|---|
| AGX Orin 32GB / 64GB | Fits with margin | 8 or 12 cores at 2.2 GHz against 7 to 11 A78 cores needed; the GPU (1792 or 2048 cores) carries about 3 500 to 4 000 rollouts in the tick |
| An x86 board with a discrete NVIDIA GPU | Fits | The mass and the power, not the compute |
| Orin NX 16GB | The lidar nearly, the stereo set not | The GPU: 8192 rollouts take 30 to 40 ms, so about 2 000 or fewer fit the tick (item 28 step 1 measures what the flight loses); the CPU: the lidar's 7 to 8 cores at p50 against 8, short at p95; the stereo set's 9 to 11 against 8, about 40 percent short while the matcher is on the CPU |
| Orin NX 8GB | No | Six cores: 1.5 times short on the lidar, 1.8 on the stereo set |
| The CPU alone (item 28, way A, 2026-10-30) | No | The CPU engine on one thread does 0.39 ms a rollout of 80 steps: 256 rollouts take 114 ms a tick on a Zen 3 core (r2482, the clear location flown at 1.474 m/s), so the tick's 150 ms holds a few hundred rollouts, not the 2048 of K48; a board without a GPU needs the Vulkan engine (way B) or a many-core CPU with the rollouts spread over threads |
| Orin Nano 8GB, the Super kit | No; the bench | Six cores at up to 1.7 GHz, another 15 percent behind the NX 8GB; the GPU of the NX's class at a lower clock |
| VOXL 2 | Perhaps | No CUDA, the MPPI on Vulkan (item 28 way B, 2026-10-30; the Adreno's count unmeasured); by CPU it would stand with the NX 16GB |
| Raspberry Pi 5, RK3588 | No | No CUDA; four to eight cores |

What could close the gap, by the size of the lever:

1. **The rollouts, 8192 to about 2048.** The one blocker common to every
   Jetson; item 28 step 1 flies the four counts and says what the speed
   and the true clearance lose.
2. **The stereo matcher off the CPU**: 2.2 to 2.4 cores of the stereo
   set's 4.3 to 4.6. Depth on the camera (build C2, the OAK-D Pro W: the
   CPU freed, a shorter range, $276 more) or the matching on the GPU (item
   26). With it the stereo set falls to about 2.2 Zen 3 cores, 4 to 5 A78,
   and the Orin NX 16GB fits with margin.
3. **The mission monitor's 1.03 cores**: what of it flies and why it costs
   that much is to be measured; up to a core for nothing.
4. **The memory on the lidar, 1.2 to 1.4 cores**: the simulated sphere
   gives 651 thousand points a second; a Livox Mid-360 gives about 200
   thousand and no sphere, so the cost falls on the real sensor while the
   estimator gains the sweep's motion compensation (item 25's lidar
   recording, [localization.md](localization.md)).
5. **The controller's CPU, 1.5 to 2.0 cores, and the tick at 24.6 ms**:
   the horizon's assembly (12 ms), the re-simulation of the chosen
   sequence on the CPU and the planner's 150 ms in its own thread; fewer
   rollouts relieve the CPU a little, and the tick on an Arm core is a
   rework or a slower tick, the hardest of the five.

With levers 1 and 2 the lidar and the stereo set both fit the Orin NX 16GB
by this arithmetic; the NX 8GB and the Nano Super need levers 1 to 3
together and stay at the edge. None of it is measured on an Orin: item 27
block 2 and item 28 step 1 are where the numbers come from without a board.

## The Lidar Set In Tunnels

A level tunnel longer than the lidar's range leaves its axis unobserved by the scans, and of three sources of the
motion along it measured in the simulator the forward stereo pair is the one that holds it (specification K129,
2026-12-20; the registration by the walls' relief and a camera looking down under the forward light do not). A
vehicle built on the lidar set that is to fly such tunnels therefore carries the pair of the table below and the
flood light as well: the two global-shutter cameras on the 0.20 m bar ($173.62 the kit; its mass is not in this
document's sources) and half a core of the computer for the tracker and the filter, 3.1 cores while the stereo
process still computes its depth beside them ([resource_budget.md](resource_budget.md)). Nothing of it has been
bought or flown.

## Stereo Cameras

The simulated pair is the yardstick: 0.20 m of baseline behind a 120 degree
lens at 1280 px gives 8.6 m of confident depth and 3.5 to 4.1 m/s of forward
speed by the braking contract; a confident range scales with the square root
of baseline times focal length ([camera_perception.md](camera_perception.md)).

| Camera | Baseline, field of view, sensor | Price | Fits | Why |
|---|---|---|---|---|
| Two global-shutter 1 MP cameras on a 0.20 m bar (Arducam's OV9281 stereo kit) | the baseline chosen; 1280 x 800; lenses chosen (120 degrees wanted) | $173.62 the kit [4] | **Yes, the simulated geometry** | The only option with the simulated baseline; the stack configures a pair by its calibration and rectifies it (K33), so a custom pair needs a calibration, not code. Open: the kit's hardware synchronisation (not confirmed by the listing), 120 degree lenses, and the matcher's 1.4 to 2.3 cores (on the CPU, or the GPU with roadmap item 26) |
| Luxonis OAK-D Pro W | 75 mm, 127 degrees horizontal (OV9282, 1280 x 800, global shutter), IR flood LED and dot projector, IMU, depth computed on the camera | $449 [5] | Yes, slower | The baseline is about 0.4 of the simulated one: about 0.6 of its confident range at a similar focal length, so a lower top speed (to measure). Its depth on the camera frees the onboard CPU, and its IR flood is light of its own in the dark. Needs a small node to hand its depth to the obstacle memory, which takes the stereo node's returns today |
| Luxonis OAK 4 Lite (announced 2026-12) | 75 mm, 1 MP global shutter pair, a 48 MP colour camera; a processor of 32 TOPS on the camera (six cores, 8 GB) that computes a learned stereo depth; PoE+ or USB-C, IP67; a variant with a time-of-flight sensor of 804 x 672 at 30 Hz (0.2 to 6 m narrow, 0.5 to 5 m wide) fused with the stereo on the camera, from May 2027 | not priced in its announcement (pre-orders; the OAK 4 line began at $749) [29] | To be read | The OAK-D Pro W's baseline, so the same shorter range and lower top speed; the depth is a network's, on the camera, which the stack would take as a depth image and not certify free space by (roadmap item 50), or ignore and rectify the pair itself. The lens's field, the IMU and the mass are not in the announcement. The time-of-flight variant is the one worth reading when it ships: a dense depth on a wall with no texture, where the pair is blind |
| Intel RealSense D455 | 95 mm, 87 x 58 degrees, global shutter, IR projector, IMU | €622 excluding VAT (a distributor) [6] | Yes, narrow | Longer range than the OAK, but half the simulated vertical field (58 against 104 degrees): more of a motion goes unseen and is held to the unobserved speed |
| Intel RealSense D435i | 50 mm, 87 degrees | about €577 the D435if (a distributor) [6] | No | A short baseline: depth too short for the braking contract at speed |
| Stereolabs ZED X Mini | 50 mm, 110 degrees (2.2 mm lens), GMSL2, IMU | $549, plus $379 for a GMSL2 capture card [7] | No | A short baseline; the depth comes from the vendor's SDK on the GPU |

## Time-Of-Flight Ring

| Unit | Zones, field, range | Price | Fits | Why |
|---|---|---|---|---|
| ST VL53L5CX on a carrier (Pololu #3417) | 8 x 8 zones, 45 x 45 degrees (65 diagonal), up to 4 m, up to 15 Hz at 8 x 8 | $24.95 each, six $149.70 [8] | **Yes** | The simulated unit as it is ([camera_perception.md](camera_perception.md)); six on one I2C bus need their addresses set or a multiplexer. No driver in the stack yet |
| ST VL53L8CX on a carrier (Pololu #3419) | the same matrix, better in ambient light | not priced | Yes | The same contract |
| ST VL53L9CX (in OpenMV's lidar camera module, announced 2026-12) | 54 x 42 zones over about 55 degrees across, about 29 frames a second, 3 to 7 mm of noise on a flat surface by the module's maker; the range not stated on its page, bright sunlight untested | not priced; pre-orders, a first run of 100 units [28] | To be read | Thirty-five times the zones of the ring's unit in one field: a candidate for the forward or the downward unit (the landing patch of roadmap item 64, the blind descent), or a depth camera for a small airframe (item 30). The module is built for OpenMV's own camera board (the N6) and carries a colour sensor; what matters here is the sensor, whose datasheet (range, ambient light, interface) is read when a vehicle is planned |

## 3D Lidar

| Lidar | Field, rate, range, mass | Price | Fits | Why |
|---|---|---|---|---|
| Livox Mid-360 | 360 x 59 degrees (-7 to 52), 200 000 points a second, 10 Hz, 40 m at 10 percent reflectivity, 265 g [9] | $979 (Livox's list price, September 2026) [10] | **Yes, with work** | The range covers the 14 m guaranteed detection with margin. The field leaves the cones above 52 and below -7 degrees unseen (an up and a down time-of-flight unit, 2.8 m, cover the near part); a non-repetitive scan over 100 ms needs motion compensation, which the lidar-inertial estimator does not have |
| Unitree L2 | 360 x 96 degrees, 64 000 points a second, 30 m at 90 percent, 15 m at 10 percent, 230 g [11] | $419 [11] | Marginal | The wider field and the lowest price; 15 m on dark surfaces is the guaranteed range with nothing to spare, and a tenth of the simulated point rate reaches the obstacle memory |

## Autopilot, Airframe And The Rest

| Part | Price | Fits | Why |
|---|---|---|---|
| Holybro Pixhawk 6C | $211.99 [12] | Yes | PX4 with uXRCE-DDS, as in the simulator; the agent link is UDP only today (roadmap item 27 block 2) |
| Holybro X500 V2, PX4 development kit | $507.99 at Holybro (offered with the Pixhawk 6C or 6X; what the 6C kit includes to confirm) [13]; $946 to $1 150 with the 6X elsewhere [13] | Yes | The airframe the simulated model is fitted to, not a requirement (specification V7); 610 g, 500 mm, about 18 min of hover with no payload on 4S 5000 mAh, a payload of 1.5 kg without the battery at 70 percent throttle by Holybro, about 1 kg with a 4S 5000 mAh by a retailer [14] |
| Flood LED with a switchable driver that reports its state | not priced | Needed on the camera builds | The carried light (K11, K12); the light's own health reading lets the vehicle tell a failing light from a dark place, which today it cannot (specification I7; roadmap item 29, F18) |
| Radio control with a kill switch, telemetry radio, 4S battery | not priced | Needed | The pilot's authority and the kill switch (K29); the main battery's return (K32) |

### Complete Vehicles Of The Class Products Go To

| Vehicle | Size, mass | Flight time | On board | Price |
|---|---|---|---|---|
| ModalAI Starling 2 | 220 mm across, 280 g at take-off | over 40 min | VOXL 2, three tracking cameras, a colour camera, a time-of-flight camera, PX4 | $2 949.99 [24] |
| ModalAI Starling 2 Max | 322 mm, 500 g, 500 g of payload besides | over 55 min | VOXL 2, PX4 | $2 999.99 [24] |
| The x500 today | 500 mm, about 2 kg built | about 18 min without payload | any computer, a Pixhawk | $508 to $1 150 the kit |

Development vehicles both, not products; what they show is the class: a
VOXL 2 makes a vehicle of a few hundred grams that flies two to three
times as long as the x500. Whether the x500 is the vehicle at all is open
(specification V7); its size against the routes flown is in
[design_questions.md](design_questions.md) and roadmap item 30.

## Builds

Totals are of the priced parts; the carrier board (€165 to $309), lenses,
light, battery, radios, cabling and mounts come on top, and the autopilot's
$212 too if the airframe kit does not include it. The same builds counted
the other way, with the carrier board and the autopilot apart from a frame
kit without one, are compared with the builds without CUDA below.

| Build | Parts | Priced total | Status | Why |
|---|---|---|---|---|
| C1. Cameras, the simulated geometry | Orin NX 16GB, a 0.20 m global-shutter pair, six VL53L5CX, a Lepton 3.5 core, light, Pixhawk 6C, X500 V2 | $1 994 | **Recommended for the camera profile** | The geometry the speeds were measured with; the cheapest sensors; costs a calibration and the matcher's cores |
| C2. Cameras, depth on the camera | Orin NX 16GB, OAK-D Pro W, six VL53L5CX, a Lepton 3.5 core, light, Pixhawk 6C, X500 V2 | $2 270 | Fits, slower | Frees the CPU and brings its own IR light; a shorter range and a depth adapter to write |
| L1. Lidar | Orin NX 16GB, Livox Mid-360, an up and a down VL53L5CX, a Lepton 3.5 core, Pixhawk 6C, X500 V2 | $2 700 | **Recommended for the lidar profile** | The range the lidar profile's speed rests on; needs motion compensation in the estimator; the core because the lidar cannot tell hot smoke from cold (r2276, K49), read on the lidar set by a node of its own (accepted 2026-10-28), the turn at 0.8 rad/s until the estimator compensates the sweep's motion |
| L2. Lidar, cheap | Orin NX 16GB, Unitree L2, an up and a down VL53L5CX, Pixhawk 6C, X500 V2 | $1 976 | Marginal | Range and point rate at the edge of what the lidar profile assumes |
| B. Bench | Orin Nano Super developer kit with the camera of C1 or C2 | $573 to $848 | For the bench | The arm64 build, the stack on recorded data and the cameras on a bench (roadmap item 27's first steps); not for flight |
| Not fitting | a VOXL 2, a Raspberry Pi, an Orin Nano in flight, an AGX Orin on the X500 | — | No | No CUDA; too few cores; too heavy for the airframe |

## Without CUDA

What the boards above would be if the MPPI engine had a backend without CUDA
(roadmap item 28: a CPU cannot carry the rollouts in flight, so the backend
is another GPU interface, Vulkan compute or OpenCL). Against it stands the
Orin NX 16GB's GPU, 1.9 to 2.4 TFLOPS in FP32 [15], itself four and a half
to six times smaller than the development host's: every board here flies
fewer rollouts than 8192, and how many are enough is item 28's first step.

| Computer | CPU | GPU | Price, mass | Would fit | Why |
|---|---|---|---|---|---|
| An x86 board with a strong CPU and an integrated GPU, e.g. LattePanda Sigma (Core i5-1340P) | 12 cores, 16 threads, near the development host | Iris Xe, about 1.9 TFLOPS (80 execution units at 1.45 GHz, by arithmetic), the Orin NX's level | A$1 240 to 1 310; 438 g; 7 W headless to a 44 W processor [16] | In compute yes, with Vulkan or OpenCL | Heavy for the X500 V2's payload of about 1 kg |
| ModalAI VOXL 2 (QRB5165) | 1 Cortex-A77 at 3.09 GHz, 3 at 2.42, 4 Cortex-A55 | Adreno 650, OpenCL 2.0 and Vulkan 1.1 [17]; its FP32 rate not found, about 1 TFLOPS is a guess | $1 249.99 with the autopilot; 16 g [3] | Perhaps, with work | The Vulkan backend exists (item 28 way B; the RTX 3060 carries 8192 rollouts in 10.8 ms on it, 1.4 to 1.6 times CUDA's time): fewer rollouts on the Adreno, the stereo depth on its own accelerators; four large cores against the stack's 3.4 to 5.7 Zen 3 cores at p95, to measure |
| Rockchip RK3588 (Radxa ROCK 5B+, 16 GiB) | 4 Cortex-A76 at 2.4 GHz, 4 Cortex-A55 | Mali-G610 MP4, 0.25 to 0.45 TFLOPS as measured [18] | about $120 to $190 [18] | Not for flight | A GPU four to eight times smaller than the Orin NX's and four large cores; a cheap bench or a machine for continuous integration |
| Raspberry Pi 5 | 4 Cortex-A76 | small | — | No | Neither the CPU nor the GPU |
| AMD Ryzen mini boards (Radeon 780M) | 8 Zen 4 cores | larger than the Iris Xe | not priced | In compute yes | Heavy and power-hungry |

### Cheaper Or Simpler Without CUDA?

The computer and the autopilot are where the builds differ:

| Computer and autopilot | Parts | Price | Mass | Flies the stack? |
|---|---|---|---|---|
| Jetson (today's builds) | Orin NX 16GB $999, an A603 carrier €165 to $309 [19], a Pixhawk 6C $212 | about $1 380 to $1 520 | the module, carrier, heatsink and Pixhawk, not weighed | Yes; an arm64 build and fewer rollouts to come |
| VOXL 2 | one board, PX4 on it | $1 250 | 16 g the board | Perhaps: the Vulkan backend flies on the RTX 3060 (item 28 way B, 2026-10-30: parity with CUDA, the population 1.4 to 1.6 times CUDA's time; the Adreno 650's count unmeasured), the CPU tight; its PX4 carries the uXRCE-DDS path the stack uses (`voxl-microdds-agent`, UDP 8888, `/fmu/...` topics; docs.modalai.com, 2026-10-30), PX4 1.18 in SDK 1.8; ROS 2 Foxy native, a newer ROS 2 in Docker (roadmap item 37's table) |
| x86 with an integrated GPU (LattePanda Sigma) | the board A$1 240 to 1 310 (about $810 to $860), a Pixhawk 6C $212 | about $1 020 to $1 070 | 438 g, 7 to 44 W | In compute yes, with a Vulkan or OpenCL backend |
| RK3588 (ROCK 5B+) | the board $120 to $190, a Pixhawk 6C $212 | about $330 to $400 | light | No: the GPU and the CPU too small; a bench |

Whole builds, counted alike: an X500 V2 frame kit without an autopilot
(frame, motors, ESCs) at about €380, some $420 [22]; six VL53L5CX at $150
(two on the lidar builds, $50); light, battery and radios left out, the same
for all.

| Build | Perception | Total |
|---|---|---|
| Jetson with its own pair on CSI (C1) | $174 | about $2 135 to $2 265 |
| Jetson with an OAK-D Pro W (C2) | $449 | about $2 410 to $2 540 |
| VOXL 2 with an OAK-D Pro W | $449 | about $2 270 |
| x86 with an OAK-D Pro W | $449 | about $2 060, perhaps with a larger frame |
| Jetson with a Livox Mid-360 | $979 | about $2 840 to $2 970 |
| VOXL 2 with a Livox Mid-360 | $979 | about $2 700 (Ethernet through an expansion board, not checked) |
| x86 with a Livox Mid-360 | $979 | about $2 490 |

A camera pair of one's own on CSI ($174) belongs to its platform: an x86
board has no CSI and the VOXL 2 its own camera family, so the camera builds
without CUDA would most likely take a USB stereo camera at $449, and that
eats the saving. The cheapest camera build that flies, the Jetson with its
own pair, costs about what the builds without NVIDIA cost.

- **Cheaper:** a little. The VOXL 2 saves about $140 to $270 on the computer
  and the autopilot (5 to 10 percent of a build), an x86 board about $350 to
  $450 (15 to 20 percent) and weighs 0.3 to 0.4 kg more, which costs flight
  time and perhaps a larger frame. The cheap boards (RK3588, Raspberry Pi)
  do not carry the stack.
- **Simpler in hardware:** the VOXL 2 alone, one board in place of a
  computer, a carrier and a Pixhawk, some 100 to 200 g lighter (an estimate,
  nothing weighed). An x86 board is harder: mass, power, cooling.
- **Simpler in software:** none. Each needs a Vulkan or OpenCL backend (L to
  XL, weeks, roadmap item 28) and the controller tuned again on fewer
  rollouts. One thing goes the other way on x86: no arm64 port, which the
  Jetson still needs (item 27 block 2).
- **Whether it pays:** weeks of a backend against $150 to $450 a vehicle
  pays for a fleet of tens, or where mass and size matter, and the vehicle
  is meant to be made in numbers (specification R6): at a hundred vehicles
  the saving is $15 000 to $45 000, and the VOXL 2's 16 g and integration
  make a smaller, lighter vehicle possible. The larger lever is below.

Read again on 2026-10-24 against the measured gap ("The Compute Gap,
Measured" above): the arm64 build opens no board by itself, since every
Jetson is arm64 already; it is the prerequisite of every board but an x86
one, not a lever. A backend without CUDA opens the VOXL 2 and the x86 boards
with an integrated GPU, and nothing cheaper: the RK3588 and the Raspberry Pi
stay out on both the CPU and the GPU. On the CPU side the VOXL 2's four
large cores (one Cortex-A77 at 3.09 GHz, three at 2.42) come to roughly 2.5
to 3 Zen 3 cores by the per-clock rule above, against the onboard set's 3.4
to 3.8 on the lidar and 4.3 to 4.6 on the stereo set at p50: a quarter to
two fifths short before the matcher is moved to its own accelerators and the
rollouts cut, so the VOXL 2 needs levers 1 and 2 of the gap as the Orin NX
does, and the saving it brings ($140 to $270 a vehicle, 5 to 10 percent)
buys mass and integration more than money. The x86 board fits the CPU
outright and saves $350 to $450 (15 to 20 percent) at 0.3 to 0.4 kg more.
Neither saving approaches the $600 to $1 300 a vehicle that a stack fitting
an Orin Nano or an RK3588 would save, which is the appetite's lever below.

## For A Product Made In Numbers

The vehicle is meant to be a product made in numbers (specification R6), so
the registry is read for the cost of a vehicle's parts and its mass, not for
one prototype.

- **The largest lever is the stack's own appetite for compute.** It needs
  3.4 to 5.7 Zen 3 cores at p95 and 6.4 ms of an 11 TFLOPS GPU a tick
  ([resource_budget.md](resource_budget.md)); the boards that carry it cost
  about $1 000 to $1 500 with the autopilot. A stack that flew on an Orin
  Nano ($399) or on a board of the RK3588 class ($120 to $190) would save
  $600 to $1 300 a vehicle, more than any choice of GPU interface. The
  levers: fewer rollouts (roadmap item 28, its first step), the stereo
  matching off the CPU (item 26), the persistent planner's budget (it spends
  its whole 150 ms, a setting), the memory's cost; each measured, none
  bought by flying worse (R1 to R3).
- **The camera build is the base product.** A lidar ($419 to $979) is a
  variant for those who pay for it; the camera pair of the project's own
  (calibrated by K33) over a packaged stereo camera at $449; the ToF ring's
  sensors are cheap.
- **One board for the computer and the autopilot**, the VOXL 2's class, or a
  system-on-module on a carrier board of the project's own: fewer parts, less
  mass, less cabling to assemble.
- **The prices here are single units**, but NVIDIA's $999 for the Orin NX
  16GB is already its price per thousand; at volume a module goes on a
  carrier board of one's own.

The questions that move the choice most, and the owner's answers of
2026-10-13 (specification R6, V7):

- **The market: not set.** The vehicle goes where it fits best and is most
  convenient. Should that be government customers in the United States, the
  rules on parts made in China (NDAA, the Blue UAS lists) would exclude much
  of this registry (Livox, Unitree, Rockchip, many hobby autopilots) and
  favour the VOXL 2, which ModalAI places in the Blue UAS Framework [23].
  The Jetson itself is not excluded (NVIDIA is a United States company and a
  compute module is none of the restricted categories); a Jetson build for
  that market replaces its autopilot (Holybro) and its cameras (Arducam). The
  owner's emphasis of 2026-10-24: the VOXL 2 is the board the backend without
  CUDA (roadmap item 28, way B) would be built for, as the support of a
  possible entry into that market; the lists and the rules of 2026 are to be
  checked against the buyer when the market is chosen.
- **The target price: not set.** The hardware is made cheaper by adapting
  the software, never at the cost of the product's quality, the flight speed
  included.
- **The size and mass class: open.** The 500 mm quadcopter was chosen at the
  project's start and is neither a goal nor a constraint; a smaller or
  lighter vehicle is a candidate, and the boards that integrate the computer
  and the autopilot (the VOXL 2's class) are what makes it possible.

## What The Software Supports Today

| Sensor | In the simulator | For real hardware |
|---|---|---|
| Stereo pair | Gazebo's images taken inside the depth node's process | Plain `sensor_msgs/Image` with the pair's calibration and rectification (K33, run on EuRoC's 752 x 480 pair); no camera driver, the pair's stamps taken as equal |
| Depth from the camera itself | — | Not supported: the obstacle memory takes the depth node's returns; an adapter node is to write |
| Time-of-flight ring | Gazebo's `gpu_lidar` in the 8 x 8 layout | No driver |
| 3D lidar | An organised 360 x 181 cloud, no motion during a sweep | No driver adapter; the sweep's stamp at its middle at least: on a real OS1-16 sweep stamped at its start (NTU VIRAL eee_01, 2026-10-27, K50) the estimator lost its map at 228 s, stamped at the sweep's middle it drifted 0.20 % of 237 m, FAST-LIO's per-point compensation 0.42 % |
| IMU | PX4's `sensor_combined` over uXRCE-DDS | Carries over; the cameras' and lidars' own IMUs are unused |
| Light | Set by the evaluation, its charge simulated | No control and no telemetry |
| Autopilot | PX4 SITL over uXRCE-DDS (UDP) | Carries over; the serial link and the parameter set for a real vehicle (K34) |

## What This Registry Does Not Know

- How the stack runs on any Orin: no arm64 build, no measurement. The first
  number to take is the camera and the lidar profile's cores and tick on an
  Orin NX 16GB with recorded data.
- How many rollouts the Orin NX's 1024 CUDA cores carry in the tick, and
  what fewer rollouts cost the controller.
- The mass and the power of each build against the X500 V2's payload and
  hover time; nothing has been weighed.
- Whether a real light's reach and spread match the simulated one, and how
  the camera's gain behaves with it.

## Sources

Prices and specifications as found on 2026-10-13.

1. Jetson module prices after the July 2026 increase: [CNX Software, 2026-07-22](https://www.cnx-software.com/2026/07/22/nvidia-increases-the-price-of-jetson-modules-and-devkits-by-up-to-101/), [Notebookcheck](https://www.notebookcheck.net/Nvidia-quietly-increases-Jetson-prices-by-up-to-101.1348323.0.html).
2. Developer kits and AGX modules: [HWBusters, 2026-07-21](https://hwbusters.com/news/nvidia-jetson-prices-jump-up-to-101-the-249-orin-nano-super-is-now-399/).
3. [ModalAI VOXL 2](https://www.modalai.com/products/voxl-2).
4. [Arducam OV9281 stereo kit at RobotShop](https://www.robotshop.com/en/arducam-stereoscopic-camera-kit-w-1mp-ov9281-2x-camarray-stereo-camera-hat.html).
5. [OAK-D Pro W at Streakwave](https://streakwave.focuspointsap.com/luxonis-oak-d-pro-w-12mp-imx378-wide-fixed-2xov9282-ir); specifications: [Luxonis](https://docs.luxonis.com/hardware/products/OAK-D%20Pro%20W).
6. [RealSense at RS Components](https://benl.rs-online.com/web/b/realsense); D455 specifications: [Framos](https://framos.com/en/products/depth-camera-d455-bulk-24722).
7. [ZED X Mini at Stereolabs](https://store.stereolabs.com/products/zed-x-mini-stereo-camera).
8. [Pololu VL53L5CX carrier](https://www.pololu.com/product/3417/specs).
9. [Livox Mid-360 specifications](https://www.livoxtech.com/mid-360/specs).
10. [DroneXL, 2026-09-21](https://dronexl.co/2026/09/21/livox-mid-360l-lidar-half-point-rate-robots/).
11. [Unitree L2](https://shop.unitree.com/collections/education-industry/products/unitree-4d-lidar-l2).
12. [Holybro Pixhawk 6C](https://holybro.com/products/pixhawk-6c).
13. [Holybro X500 V2 PX4 development kit](https://shop.holybro.com/x500-kit_p1180.html); [the 6X kit at Pyrodrone](https://pyrodrone.com/products/holybro-x500-v2-pixhawk-development-kit-with-the-pixhawk-6x-standard-m10-gps-915mhz-telemetry-radio).
14. [X500 V2 specifications at Elektor](https://www.elektor.com/products/holybro-x500-v2-arf-drone-kit), [mybotshop](https://www.mybotshop.de/Holybro-X500-V2-ARF-Kit_15).
15. [Jetson Orin NX 16GB at flopper.io](https://flopper.io/gpu/nvidia-jetson-orin-nx-16gb) (2.4 TFLOPS at 1173 MHz; 1.9 at 918 MHz by arithmetic).
16. [LattePanda Sigma at TechRadar](https://www.techradar.com/pro/lattepanda-sigma), [at Core Electronics](https://core-electronics.com.au/lattepanda-sigma-the-small-hackable-x86-windowslinux-single-board-computer-server-16gb-ram.html).
17. [Adreno 650 at Notebookcheck](https://www.notebookcheck.net/Adreno-650-vs-Adreno-640_9971_9446.247598.0.html).
18. [RK3588 boards at CNX Software](https://www.cnx-software.com/?p=94999), [ROCK 5B+ at RS](https://uk.rs-online.com/web/p/rock-sbc-boards/0162225?gb=s), [clpeak on a Mali-G610](https://monolithe.proj.lip6.fr/assets/benchmarks/clpeak/clpeak_opi5_gpu.txt).
19. [The A603 carrier at Robocraze](https://robocraze.com/products/seeed-studio-a603-carrier-board-for-jetson-orin%e2%84%a2-nx-orin%e2%84%a2-nano), [at rcdrone](https://rcdrone.top/ja/products/a603-carrier-board-for-jetson-orin%E2%84%A2-nx-orin%E2%84%A2-nano); Mouser lists it at €165.46.
20. [reComputer J4012 at Hackster](https://hackster.io/products/buy/111291).
21. [PX4's uXRCE-DDS bridge](https://docs.px4.io/main/en/middleware/uxrce_dds.html) (nothing on the VOXL 2 there).
22. [X500 V2 ARF kit at Elektor](https://www.elektor.com/products/holybro-x500-v2-arf-drone-kit) (€379.95), [the frame kit at Flying Tech](https://www.flyingtech.co.uk/product/holybro-x500-v2-quadcopter-frame-kit/).
23. [ModalAI's VOXL 2 launch, 2022](https://www.modalai.com/blogs/press-releases/modalai%E2%93%A1-launches-voxl%E2%93%A1-2-the-smallest-smartest-blue-uas-framework-autopilot-at-16g).
24. [Starling 2](https://modalai.com/starling-2), [Starling 2 Max](https://modalai.com/starling-2-max) at ModalAI.
25. [Jetson Orin Nano Super Developer Kit at NVIDIA](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/nano-super-developer-kit/) (67 INT8 TOPS, 1024 CUDA cores, 32 tensor cores, 6 Cortex-A78AE, 8 GB, 7 to 25 W); the GPU's 1020 MHz from [CNX Software's spec list](https://cnx-software.com/2024/12/18/249-nvidia-jetson-orin-nano-super-developer-kit-targets-generative-ai-applications-at-the-edge/); 1024 x 2 x 1.02 GHz = 2.1 TFLOPS dense FP32, derived as item 28 derives the Orin NX's.
26. [FLIR Lepton 3.5 at GroupGets](https://groupgets.com/products/flir-lepton-3-5) ($164.00, 160 x 120, 57 degrees with shutter, radiometric; DigiKey part 500-0771-01 at $131 to $164 by region).
27. [AVerMedia D137](https://professional.avermedia.com/product-detail/D137) (the specification table and the description, read on 2026-11-20; part number 61D137CB01AC, no price), [the D137 at Unmanned Systems Technology](https://www.unmannedsystemstechnology.com/company/avermedia-technologies/d137-carrier-board/).
28. [OpenMV, "Introducing the LiDAR Camera Module"](https://openmv.io/blogs/news/introducing-the-lidar-camera-module) (read on 2026-12-06).
29. [Luxonis on Open Robotics Discourse, "OAK 4 Lite: on-device neural stereo and optional ToF fusion"](https://discourse.openrobotics.org/t/oak-4-lite-on-device-neural-stereo-and-optional-tof-fusion-and-a-question-about-depthai-ros/60540) (2026-12-03, read on 2026-12-06); [the OAK 4 line](https://www.luxonis.com/oak4).
