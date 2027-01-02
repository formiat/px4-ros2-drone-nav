# Gazebo Roadmap

## Dependency Model

Roadmap numbering identifies project milestones; it is not always a strict
execution order. The dependency annotations below use three meanings:

- **hard prerequisite**: implementation cannot begin meaningfully before the
  prerequisite contract exists;
- **validation prerequisite**: the feature can be developed independently, but
  its complete mission-level acceptance requires the prerequisite;
- **independent recurring workstream**: work may run in parallel with any
  milestone and should be repeated as the architecture evolves.

The requirements, invariants and acceptance conditions every item is built
and accepted against are in [`specification.md`](specification.md).

Numbers are stable identifiers. A completed item keeps its number, is
summarized in the Completed section at the end of this file, and is never
renumbered or reused; a new item takes the next free number.

## Version 1.0

**Type:** the project's scope. Proposed in the owner's discussion of
2026-11-22 and recorded at the owner's word, with the agent's amendments
(named in the commit); the composition stays the owner's to change. A MAJOR
version is the owner's word ([release_process.md](release_process.md), step
1); this section says what that word would stand on, so that the roadmap has
an end and "done" is a moment. Twenty-seven items were open with those
proposed the same day, and the open ones grow (items 21 and 43 did; item 43
was closed on 2026-12-02); thirty stand above "Completed" on 2026-12-24.

Version 1.0 is the stack that a team with a vehicle could take, fly in the
simulator on its own host in an afternoon, trust, and build on. It is
reached when all of the following hold on one commit:

1. **Safety.** Item 43 is closed, all seven points (done, 2026-12-02; its
   full set flew without a contact on 2026-12-03, and the two lines it left
   in the register belong to point 6 below). Of item 44, the layers
   that need no hardware are built and flown in the simulator: the law for a
   slow computer, the staged failsafe, the external PX4 mode, the flight
   supervisor in its own process and the manager of estimators (the first
   three shipped in v0.9.0; the supervisor built and flown on 2026-12-07;
   the manager of estimators measured on 2026-12-08 and not built: on the
   record that carries both sensors no stretch pays for a switch, K108; the
   failsafe's safety area built and flown on 2026-12-22, K131). The safety
   filter is in only if a measurement over the kept flights shows what it
   would have corrected: it stands between the horizon and every command,
   and every acceptance is flown again for it. The sensors' synchronisation
   stays a design, since it needs the sensors (item 27 since 2026-12-18).
2. **One vehicle, one profile.** Item 45 is done: the cave and the open sky
   are flown by one launch. Item 39's register rows that touch an acceptance
   are closed or named.
3. **A bounded estimate.** Item 41 is done for the stereo set, where its
   stage 0 said the item goes on. For the lidar set the need is measured in
   the held-out worlds, and the closure is built only if that measurement
   says a mission needs it. (It did, K93; the lidar set's closure was built
   and flown on 2026-12-08, K107, item 41's record; where the camera block
   is mounted beside the lidar an unobserved axis and the heading are held
   since 2026-12-20 and 23, K129 and K133.)
4. **Missions.** Beyond "fly to a point" and the survey, two of item 47's
   modules exist. The patrol and the inspection of an object are proposed,
   being the nearest to the core as it is. They are commanded through item
   59's interface and its station in the simulator (stages 0 and 1); the
   map, the picture and the link's model may follow in a 1.x release. (The
   two modules exist since 2026-12-09, flown on both sensor sets and ordered
   through the interface by the scripted station of stage 0; the station of
   stage 1 is not built. The patrol's condition on its laps, by the measure
   the owner set on 2026-12-18 (specification R10), is met by the group of
   four flights of 2026-12-17 and 18; of three patrols on the lidar flown on
   2026-12-19 after K127 one has two later laps under its first by more
   than 3 percent, on a stand in a shaft's throat: the register's row on
   the holds at surfaces.)
5. **People can come in.** Item 46 runs (the build, the tests, the replay
   gate and a short flight; since 2026-12-25 the replay of both kept records
   and a short flight of the lidar set run on GitHub, the item's wording
   met). Item 49's guide and map are written on the
   release's code. Item 57's benchmark is published with this stack as its
   baseline; another stack's table is that item's completion and does not
   hold the release. Item 58's report stands complete in the repository; its
   submission is the owner's.
6. **The whole acceptance.** Every world on both sensor sets is flown on the
   release's commit, with every R requirement of the specification met or its
   gap named in the register, as v0.8.0 was cut. (The set is forty-three
   flights since the owner's decision of 2026-12-06, the cave and the finals
   world on the stereo set in none; flown once on 2026-12-19 on the code
   after v0.9.0, r5550 to r5592 on `559a4333`: no contact, the gaps named in
   the register: the lidar's Urban mean under R3's figure, the finals
   world's maze. Flown again on 2026-12-24 and 25 on the code after v0.10.0:
   first r5761 to r5803 on `feab4b63`, none annulled, no contact in flight,
   where one landing on the finals world's floor was read as a crash by the
   simulator's judge (the seam of the floor's mesh); the judge repaired, and
   every group flown on the repaired code, since each flight executes the
   judge: the finals world and Urban r5804 to r5816 (`dff3e041`), the
   meetings, the open sky and the cave r5817 to r5846 (`30b7b4d8`), forty-
   three flights, none annulled, no contact, no failed check, both Urban
   means over R3's figures (1.414 and 2.465 m/s), the finals world three
   goals of three. The gaps named in the register: the open sky's mean
   9.847 m/s under its 10.0 by the arrival's law at three stops, and one
   meeting of the camera set's nine with its stopping margin under nought
   (-0.07 m, the body from the side read for 1.5 s).)

**Not in 1.0.** These stay items and may land in a 1.x release or later:
items 15 and 48 (the fleet, a project of its own), 22, 26, 27's later
blocks, 30, 36, 37, 50, 51, 52 (recurring), 53 (R8's aim of 20 m/s), 54, 55,
56, 60, 61, 63 and 64; item 62 is recurring.

**The order proposed:** item 21's look at a body;
items 45, 44 and 46; item 41; item 49, written after the items that change
what it describes; then item 47's two modules with item 59, items 57 and 58
on the release's records, and the whole acceptance.

**The order amended** (the owner's discussion of 2026-11-27, with which the
agent agrees; recorded on 2026-11-28): item 46's runs on GitHub made green
before anything else (done on 2026-11-28: a red run teaches people not to
look, and everything after leans on a build checked at every push); item 43's
points 3 and 4, both small; item 41 for the lidar set before item 44's
manager of estimators, which switches between estimators that are sound; the
supervisor and the manager together, the supervisor reading the health the
manager states; item 59's stage 0 (the supervisor's interface of commands and
state) designed with the supervisor and not with the mission modules; item
57's stage 0 (the licences of the worlds' assets) read early and beside
everything else, since it is a reading that may forbid the publication; item
49's guide, written on 2026-11-26, brought up to date at the end; item 51's
own recordings beside everything once a camera exists, because the estimator
on real frames may reopen the base before 1.0 is frozen.

**After 1.0:** maintenance (the forks' review, the register, 1.x releases),
the benchmark's results as others send them, and the hardware when a vehicle
exists (item 27).

To be decided by the owner: whether item 21's doors and cold bodies are in
(they matter for a product among people); which two missions; whether the
lidar set's closure is in when its measurement asks for one (it did, in the
held-out worlds: K93); whether an intermediate release is cut after item 43
(decided on 2026-12-06: v0.9.0, with the safety layers, the loop closure,
the one profile, the guide and CI, a stable point before the supervisor's
rework);
whether the external PX4 mode becomes the default.

**The order of work agreed on 2026-12-23** (the owner's word, on the
agent's proposal; each a goal of its own): (A) the repairs the goal of
2026-12-18 left and the whole set, then the release v0.11.0, a stable point
before the node is cut; (B) items 46 and 52 (the replay and a flight in CI,
the node's cut, the rules' order); (C) item 59's stage 1, the station, in
Rust, with item 56's first echelon (the mission monitor, the survey's node,
the replay tools); (D) item 44's safety filter, after the cut, inside which
it stands; (E) item 47's following of a target, after the station; (F)
items 57 and 58 with item 41's references for the lidar, on a release's
records. Version 1.0 needs B, C, D and F. A is done, and v0.11.0 shipped on
2026-12-25; B's work is recorded in items 46 and 52 (2026-12-25 and 26). Placed on 2026-12-25 (the owner's word): (G) item 15's rework
with item 56's second echelon, the onboard cooperative coordination, in
Rust, after C. The goal ports the agent and the referee first, proven on a
record, then flies the shared frame, the link model, the intent and the
separation under the channel's failures; the item's stage 5 is not in it.

**Placed on 2026-12-31** (the owner's word: the works are planned and
written as goals, none is begun): (H) item 66, the stack as a PX4 mode for
a vehicle of one's own; (I) item 61's libraries. Neither stands in what 1.0
needs. Recommended and not decided: H before I (the author of the two
statements: the demand for a ready PX4 mode is the largest the records
name, the stack is nearest to it, and it yields the figures a post on PX4's
forum needs), and F out of its turn, for the report an assistant cites (the
agent, 2026-12-31). The same day the owner moved the flights the goal of
2026-12-25 left owed (item 52, "After it, 2026-12-27") from D's goal into
F's.

**The partly done items, read for what would finish each** (the owner's
discussion of 2026-12-08, read again on 2026-12-18). The rewordings of items
44, 46 and 52 below were approved by the owner on 2026-12-18 and stand in
those items; the rest are proposals.

- Item 46: the replay gate in CI with its bags as the files of a release of
  their own, checked by their digests and cached by the job; the flight "on
  a GPU runner" reworded as a short flight on the CPU engine of the MPPI in a
  slowed simulation on a free runner, since no free runner has a GPU and a
  runner of the owner's own would execute the code of others' pull requests.
  Whether the sensors render there at all is not measured. (Measured and
  built on 2026-12-25, item 46's record: the lidar renders, the stereo pair
  does not.)
- Item 52: the node cut by meaning is a refactoring the replay guards (the
  outputs on the kept bags have to stay). The ablation as written, one rule
  off at a time on the held-out worlds, is hundreds of series for 126 rules;
  its cheap form is to count in the kept flights' logs which rules never
  acted and to fly without those alone. (Done on 2026-12-26, item 52's
  record: the node is cut, and no rule read as one that never acted.)
- Item 44: the safety filter's measurement over the kept flights is offline
  and decides whether it is built; the safety area is built in the
  simulator and flown (2026-12-22, K131), checked by the flight supervisor
  on the autopilot's local position (the owner's decision of 2026-12-18: the
  autopilot's geofence needs a global position); the sensors' synchronisation needs the sensors and belongs with
  item 27; the manager of estimators is measured and not built (K108).
- Item 59: stage 1 for 1.0; stage 4's model of the link is the component
  item 15's stage 1 needs, one simulator of a channel for both.
- Item 57: stage 1, the harness parted from the stack under test, is the
  heavy one; the rest is mostly writing; another stack's table completes the
  item and does not hold 1.0.
- Item 39's stages 3 and 4 stand behind item 63 (a ground that can be told
  apart); item 36's stage 3 changes what every acceptance stands on and is
  for after 1.0 or not at all, its reason (flights in CI) being answered by
  item 46's rewording.

## 15. Realistic Cooperative Communication

**Type:** dependent realism stage.

**Hard prerequisites:** items 6 and 13.

**Validation environment:** Urban Circuit Practice 01, the cooperative
traffic scenario.

The cooperative traffic of item 6 works, but its exchange is not one a
real fleet has. Four vehicles publish a `CooperativeFlightIntent` twenty
times a second into one shared DDS topic on one host: 1 to 2 KB per
message, 20 to 40 KB/s per vehicle, every vehicle receiving every message
with no latency, no loss, no range and no partition. That is a test bench
for the separation algorithm, not a model of the air. This item replaces the
channel with one that behaves like radio, cuts the exchange to what such a
channel carries, and makes the separation survive what the channel does. The
navigation invariants hold throughout: a peer the vehicle does not hear of
is unknown, not an obstacle and not a prohibition; nothing here adds a
latch, a penalty on free space or a restriction of motion.

Order and sensor profile. Items 15 and 16 did not depend on each other, and
item 16 was done first (closed 2026-09-20). That had a reason: stage 4 below
was written for the lidar-inertial profile, and the default sensor set since
item 14 is the stereo pair, so a shared frame is better solved once, for the
estimator item 16 added, than twice. The cost of that order is that the cooperative
mission stays unflown for longer: it has not been flown since stage 0 and
not at all on the camera defaults the multi-vehicle launch now carries.

### The Host, The Sensor Set, And Why Two Vehicles And Not Four

Decided by the project owner on 2026-09-21, from the budget below rather than
from preference: **this item flies two vehicles on the 3D lidar profile**, as
an exception to the camera default of item 14. Four camera vehicles are
impossible on this workstation and four lidar vehicles would only run at a
real-time factor that makes half the record meaningless. What follows is the
arithmetic, so that the decision can be re-checked on another machine instead
of taken on trust.

The reference workstation, the one every figure in this repository was
measured on:

| | |
|---|---|
| CPU | AMD Ryzen 9 5900HX, **8 physical cores, 16 threads** |
| Memory | 30 GiB |
| GPU | NVIDIA GeForce RTX 3060 Laptop, 6 GiB |

The unit of every CPU figure below is a core as `/proc` reports it: 1.00 is
one logical CPU fully busy, and the nominal ceiling is 16.0. That ceiling is
not the usable one. Each process was measured while the machine was otherwise
idle, so it had a physical core to itself; once both SMT siblings of a core
are loaded, each thread retires less per second, the work stretches, and the
demand in wall-clock terms grows further. With the p95 of these processes
sitting 25 to 30 percent above their p50, and with the operating system and
the desktop to leave room for, **the practical ceiling for real-time work is
about 10 to 11 of the 16**, not 16.

Measured per vehicle, on single flights, from the records
([`resource_budget.md`](resource_budget.md)):

| Vehicle | Onboard cores p50 | p95 | Flights |
|---|---|---|---|
| Lidar, `gnss` (what the cooperative mission flies today) | 3.03 to 3.43 | 3.85 to 4.14 | r352 to r356 |
| Lidar, `lidar_inertial` (what stage 4 accepts on) | 3.5 to 3.8 | 4.4 to 4.7 | r405 to r434 |
| Stereo pair, `visual_inertial` | 4.89 | 5.69 | r576 |

`multi_vehicle.launch.py` gives every vehicle its own full set — the MPPI
controller in its own container, the obstacle memory, the offboard node, the
crash node, and on cameras the depth node — so those figures multiply by the
number of vehicles almost exactly. Beside them the host carries the simulator:
the Gazebo server with one GPU lidar is 0.59 cores, a PX4 SITL instance 0.19,
and the bridges, the referee, the spectator, the truth adapters and the
captures 0.3 to 1.3 together. The simulator with **one** vehicle's two
1280 x 960 cameras on the textured world is 3.3 cores on its own.

The GPU on one lidar vehicle is 42 percent at p50 and 51 at p95. It divides,
by inference and not by measurement, into the controller's 8192 rollouts
(6.4 ms of GPU time at p50 inside a tick of 23 to 25 ms, so 26 to 28 percent)
and the simulated lidar's rendering (the remaining 14 to 16). `nvidia-smi pmon
-s um` reports `sm%` per process and would settle the split on one
single-vehicle flight; it has not been run.

**Four vehicles, 3D lidar:** 12.8 cores of onboard work at p50, 0.8 of PX4,
1.5 to 2.5 of a Gazebo server rendering four lidars and serialising four
clouds, and about 1.0 of referee, spectator, bridges and captures — **about 16
at p50 and 20 at p95** against a usable 10 to 11. The GPU is 168 percent at
p50 on its own. It runs, at a real-time factor near 0.6.

**Four vehicles, stereo pairs:** 19.6 cores of onboard work at p50 before the
simulator, which must render eight 1280 x 960 cameras. **About 34 cores**, or
three to four times the machine. No parameter closes that gap; it needs a
different host.

**Two vehicles, 3D lidar on `lidar_inertial`:** 7.3 cores of onboard work at
p50 and 9.1 at p95, 0.4 of PX4, about 1.0 of a two-lidar Gazebo server and
about 1.0 of the harness — **about 8.7 at p50 and 10.6 at p95**, and 84
percent of the GPU at p50, 102 at p95. That fits at the median and touches the
ceiling in bursts. Two cheap levers are held in reserve for the bursts: the
obstacle memory's transport at 5 Hz instead of 10 (about 0.3 cores a vehicle,
and the observation age goes from 190 to 252 ms against the 600 the braking
contract charges), and the diagnostic captures off (up to 1.1 cores at p95).

### What A Low Real-Time Factor Does And Does Not Invalidate

Worth stating, because it is what makes two vehicles sufficient rather than a
retreat. PX4 SITL is lockstep, so the autopilot waits for the simulator and
the flight dynamics are not distorted by a slow host: the flight merely takes
longer in wall-clock time. The quantities this item measures — minimum
separation and its margin in metres, delivery latency and loss, the share of
flight time a peer is unknown, the frame error between vehicles — are metres,
fractions and simulation-time intervals, and none of them is corrupted.

What a low real-time factor does corrupt is what is measured on the host's
clock: the tick and planner percentiles, and the time each computation takes,
which at a factor of 0.5 is half as long in flight. Since item 20 (2026-10-05,
specification K24, K25) the onboard loop keeps the simulation clock, so it
slows with the world and its rate stays at most its nominal 50 ticks a
simulated second (the 72 against 43 measured here before was the wall timer);
the mean flight speed is measured on the simulation clock too. What is left is
that a slowed flight is flown with a faster computer than the vehicle has: on
one vehicle at 0.5 the tick took 10.8 ms of simulation against 22 at 1.0, and
2 percent of the ticks passed 20 ms against 67 to 71. A slow host still
flatters this stack, which is why slowed flights are not mixed with the
single-vehicle series.

Whether four vehicles at 0.5 are flattered is not known, and is decided by
one measurement before anything is built (the owner's decision of
2026-10-05, specification K25): four vehicles share the host, each
computation is slowed by the others, and the contention may give back what
the slowing takes. The first four-vehicle flight at 0.5 reports each
vehicle's tick in milliseconds of simulation. Near 22 ms, the tick of one
vehicle at 1.0, the contention already flies each vehicle with the computer it
has, and the flight is taken as it is. Clearly shorter, the cooperative
flights are flattered, and a relay outside the onboard code holds each
estimate, memory update and horizon until its age on the simulation clock
reaches its age divided by the factor (size M; it leaves the tick's rate as
it is). The delay is never emulated inside the onboard nodes: that would put
simulation-only behaviour into the production code.

### What Two Vehicles Cover, And What They Do Not

Every subject of this item is pairwise. The link model of stage 1 is a
component with its own contract test and is exercised by any linked pair. The
intent of stage 2 is a message size and a rate, measured per vehicle. The
separation of stage 3 is computed per pair, and the cases that matter —
a peer whose intent is late, lost or expired, an asymmetric link where one
vehicle hears and the other does not, and the determinism of complementary
maneuver choice under that asymmetry — all appear with two. The frame error of
stage 4 is a difference between two frames.

What two vehicles do not cover: a partition that hides half the fleet, the
shared budget of the telemetry-radio class across four senders, the mesh's
multi-hop relaying through a peer that hears both, and the lane capacity of a
static passage with deterministic right-of-way that item 6 accepted on four.
Those need the fleet, and the way to reach them on this host is a confirmation
flight of four lidar vehicles at a real-time factor near 0.6, whose separation,
channel and frame figures are valid and whose timing figures are stated as not
comparable. Item 6's acceptance was on four vehicles, so narrowing the
acceptance here is a deliberate narrowing and is recorded as one.

If four vehicles at a real-time factor of 1.00 are ever wanted on this
machine, the levers, with the measured or expected effect of each: the
controller's rollouts from 8192 to 2048, which divides the MPPI's share of the
GPU by about four (112 percent of the GPU for four vehicles becomes 28) at the
cost of a worse local optimum that is not measured; the lidar from 360 x 181
to 180 x 91, which divides the render, the bridge and the memory node's 0.83
cores by about four, but which is an input of the braking contract and not a
quality knob — `configuration.md` records a wall that sailed between two rows
at 10 degree spacing; the transport rate and the captures above. Together they
bring four lidar vehicles to roughly 8 to 9 onboard cores and 60 percent of the
GPU, at the price that the cooperative figures are then no longer comparable
with any single-vehicle series.

### Stage 0: Remove The Interception Missions And The Radar (Done)

The interception missions (items 1 to 5 and 6.1) and the airborne radar
they rest on leave the repository first. The radar is the one sensor of the
stack modelled from Gazebo truth with no physical counterpart on this class
of vehicle: an ideal sphere of range, bearing, elevation and radial velocity
to 100 m, where a real radar an x500 could lift is a sector with degrees of
angular error, multipath in streets and a detection range on a 0.01 m²
target that starts at a few hundred metres. The cooperative traffic does not
use it. What goes: the radar simulators, trackers, guidance, the evader and
interceptor referees and truth boundaries, the intercept launches,
scenarios, scripts, messages, tests and documentation, and the
non-cooperative avoidance parameters of the controller; 56 files and about
8 700 non-blank lines by name, plus the interception branches woven into the
multi-vehicle launch (55 references), the Makefile (19), the simulation
script (14), README (57) and `architecture.md` (43). What stays: the
multi-vehicle launch and spectator infrastructure, the cooperative agents
and referee, and the `Completed` entries 1 to 5 and 6.1 as history, each
with the line that this stage removed the feature. Done on 2026-09-17, together with the grid-city world the interception
missions flew in: the world specification, its generated SDF, occupancy, ESDF
and topology artifacts, the world generator, the two grid-city scenarios and
the grid-city make targets and wrappers went with them. Only the imported Urban
Circuit environment remains, with its point-to-point and cooperative traffic
missions. Unit and script tests were deleted rather than skipped, and no
document names a removed node, scenario or command.

Confirmed in flight by a single-vehicle series on the lidar-inertial profile,
r448 to r452 on one commit: five urban point-to-point flights of five without
a crash, 2.58 to 2.94 m/s, zero ownership gaps, planner search 152 to 156 ms
at p95. The removal itself lost four general tick diagnostics, which were
restored; the other defects the series met and repaired were older than the
removal. The cooperative traffic mission is not flight-verified after the
removal and is not flown until this item's later stages land.

### Stage 1: A Link Model Between Vehicles

A link simulator is a simulation component like the lidar: it may read the
simulator's true vehicle positions and the world to decide what radio does,
and it hands each vehicle only the messages that arrive. Every message a
vehicle sends enters the link simulator on the vehicle's own output topic
and leaves on the receiving vehicle's input topic; a contract test holds
that no agent subscribes to another vehicle's output directly, the way the
cooperative referee's ground-truth boundary holds its graph. Three channel classes, each a parameter set
of the same component, chosen per mission:

- **mesh** (Wi-Fi 802.11s or batman-adv class): a pair is linked in line
  of sight within about 150 m and behind a building within tens of metres,
  line of sight read from the world; a message reaches a vehicle out of
  direct range through peers that hear both, each hop adding 5 to 20 ms;
  loss rises with range and the mesh partitions when the vehicles spread;
- **cellular** (LTE class over a SIM): every vehicle reaches every other
  through a relay with 50 to 150 ms of latency and jitter of the same
  order, no direct links, and coverage that ends where the location goes
  indoors, in the shafts and under the covered passages;
- **telemetry radio** (900 MHz class): range over the whole location, a
  shared budget of about 100 kbit/s, latency tens of milliseconds, so the
  rate of the fleet's messages is what the budget allows.

Line of sight is one bit per pair that switches the path-loss exponent of
a log-distance model: about 2 in the open, 3.5 to 4 behind a building,
which is what leaves tens of metres of range where there is no sight line.
Received power against the receiver's sensitivity decides whether the pair
is linked, and the margin over it the loss probability. The bit comes from
the segment between the two antennas, at the vehicles' true poses, tested
against the world's geometry. Two sources exist for that test, and the
first is the one to build:

1. a world system plugin that casts the segment through the physics
   engine's collision meshes (`GetRayIntersection` of gz-physics 7, which
   the dartsim plugin of the container implements, with gz-sim 8's
   `RaycastData` component) and publishes the pair matrix on a Gazebo topic
   the bridge carries to the link simulator: exact geometry, no map, one pair
   at 10 Hz for the two vehicles of the acceptance and six for a fleet of
   four; it is checked on Urban Circuit Practice
   01 against pairs known to stand inside and outside the same structure;
2. a sampled walk along the segment through an
   evaluation-only voxel occupancy of the world built offline from the
   SDF collisions (`voxelize_sdf_collisions`), kept as the fallback because
   the urban location has no valid such map until item 11 delivers one.

The same plugin casts one ray straight up from each vehicle: a ray that
hits a ceiling puts the vehicle indoors, in a shaft or under a covered
passage, where the cellular class has no coverage. None of this reaches an
agent: a vehicle does not learn why it cannot hear a peer, only that it
cannot, and the geometry lives in the link simulator alone.

Real fleets combine a cellular link for command with a local broadcast for
deconfliction; a mission may run two classes at once, each carrying what it
is for. The parameters of each class are stated with their source, the
channel's delivery latency, loss and partition are logged per message, and
the mission check reports them per flight.

**Read on 2026-12-31: a relay between vehicles** (the owner's question,
whether a cheap Wi-Fi repeater would serve as one;
[related_work.md](related_work.md), "Read On 2026-12-31: A Relay Between
Vehicles"). Nothing is bought: a repeater of a home network repeats one
network set beforehand on one radio at 2.4 GHz, and a fleet needs a mesh
that rebuilds itself as the vehicles move. What it says for this stage: the
teams of DARPA SubT report a throughput halved at every hop and a mesh that
heals in one to ten seconds, which are the figures the mesh class of this
model is to be set against; a relay that flies pays for its place with its
battery, where theirs stood or drove; and the hardware is chosen by what
the model shows is needed (the hops, the rate, the time to heal), after
stage 2 has made the message fit a radio of the telemetry class. The safety
of a vehicle does not depend on the link: a relay betters the exchange, and
a vehicle that loses it still avoids and returns by itself (item 44).

### Stage 2: An Intent That Fits The Channel

The intent shrinks to what the channels carry: position, velocity, the
footprint, the maneuver state and a coarse predicted trajectory over the
5 s the conflict prediction already uses, within about 200 bytes, sent at 1
to 5 Hz, faster only while a conflict is predicted. The bounded validity and
the predicted trajectory that item 6 already sends are what make the low
rate sufficient: a peer is extrapolated along its last intent until the
intent expires, and an expired intent is no knowledge at all. The bandwidth
the fleet uses is measured per class against the class's budget.

### Stage 3: Separation That Survives The Channel

The separation cost and the maneuver selection are given the channel's
failures as ordinary input: a peer whose intent is late, lost, expired or
never heard; an asymmetric link where one vehicle hears and the other does
not; a partition that hides half the fleet; a message that arrives after
the vehicle it describes has moved. Complementary maneuver choice must stay
deterministic under asymmetric knowledge. The referee's separation gates of
item 6 are held under each channel class and under scripted outages of the
link simulator (an evaluation component; no fault injection enters
production code).

### Stage 4: A Shared Frame Without GNSS

The cooperative missions still fly the `gnss` profile, and the exchange of
positions works because GNSS gives every vehicle one frame. On the default
lidar-inertial profile each vehicle has its own frame with its own drift,
and a peer's "I am at X" means nothing without a common anchor. The options
are measured against each other on the cooperative scenario: a GNSS anchor
where the sky is open, relative observation of peers by each vehicle's own
lidar (a vehicle at 10 to 30 m is a return the obstacle memory already
sees), and alignment of frames through the shared world. This stage is
complete when the cooperative acceptance series flies on the lidar-inertial
profile with the multi-vehicle launch running one estimator per vehicle. Two
vehicles carry it: a frame error is a difference between two frames, and the
budget above is what the host holds at a real-time factor of 1.

The direction to measure first: vehicles share a frame, not a memory. Each
vehicle keeps its own obstacle memory, as now; occupancy is not exchanged,
because it is megabytes on a channel this item cuts to tens of bytes, and
because merging maps built under different drifts corrupts both. The frame
is fixed once, at the start, where every vehicle stands on a known pad, and
the estimator's drift (0.1 to 0.2 m over the 400 m mission on the
lidar-inertial profile) enters the separation as an uncertainty of the peer's
position that grows with the distance each has flown. The stage measures the
frame error between vehicles against the simulator's truth; if it stays
inside the margin of the 5 m separation gate, nothing more is needed.
Relative observation of peers is the second step, taken only if the first
falls short, and it is a lidar's remedy: a stereo pair with 6.4 m of
confident depth sees a peer too late for a separation of several times that.
Item 16 was done first, so this stage is rewritten for the visual-inertial
estimator before it starts: its drift, 0.1 to 0.4 percent of the path on a
first pass, is what two vehicles' frames will differ by. Item 19 measured it
on a doubled path and bounded it where a vehicle returns to ground it has
seen, by registering its depth against a map of its own; two vehicles are
two such maps, never registered against each other, and their difference is
what this stage measures.

Visualization stays as it is: one spectator owns the follow transform and the
simulator's camera and moves to the next living vehicle when its own is lost;
every vehicle's path is shown at once, and the heavy layers (the memory
cloud, the planner's markers, the execution horizon) are the selected
vehicle's only. What this stage adds is a diagnostic layer of frame
disagreement, each peer's reported position against its true one, which is
evaluation only and never reaches a vehicle.

### Stage 5: A Memory Shared Between Vehicles

Decided by the project owner on 2026-10-03, after the shared frame of stage
4, which it needs. Stage 4's direction stands for the frame: vehicles share a
frame first, and occupancy was left out there because it is megabytes on a
channel this item cuts to tens of bytes and because maps built under
different drifts corrupt each other. This stage takes both objections on.

- **What is exchanged.** Not the grid: changes of occupancy since the last
  exchange, in the shared frame, coarsened and compressed to what the
  channel class carries, with the sender's frame uncertainty beside them.
  What a link of each class can carry is measured first, and decides the
  resolution.
- **What a peer's occupancy may do.** It reaches the strategic planner only:
  the choice of route, a dead end another vehicle has already found, the
  proof that a goal is unreachable (item 19), which several vehicles close
  sooner than one. It never reaches the braking contract, the collision
  checks or the tube: those stay on what the vehicle's own sensors measured,
  and the vehicle's own measurement overrides a peer's wherever both exist.
  The invariant that space is prohibited by measurement alone is restated
  for this stage: a peer's measurement, inflated by the frame error between
  the two, is a reason to plan elsewhere, never a reason to stop.
- **The hard part is the alignment**: 0.2 to 0.7 m of frame error between
  vehicles against a voxel of 0.25 m and a rest clearance of 0.35 m. A wall
  laid half a metre off closes a doorway that is open. The stage measures
  the error between two vehicles' memories of the same surfaces, and either
  registers one against the other (the point-to-plane registration both
  estimators already carry) or inflates the peer's occupancy by it.
- **Size:** L to XL. Complete when two vehicles on the mesh class each plan
  through space only the other has seen, a dead end found by one is not
  entered by the other, and no flight shows a peer's occupancy in a braking
  or collision decision.

### Measurement And Completion

Measure, per flight and per channel class: message rate and bytes per
vehicle, delivery latency and loss, the share of flight time each vehicle
spends with each peer unknown, minimum separation and its margin over the
gate, maneuver decisions taken under asymmetric knowledge, and the frame
error between vehicles on the lidar-inertial profile. Every flight records
the resources as the single-vehicle flights do, so that the budget above is
re-derived rather than assumed, and states its real-time factor.

This item is complete when stage 0 has landed and, with **two vehicles on the
3D lidar and the `lidar_inertial` profile** at a real-time factor of 1, the
acceptance series passes under the mesh and cellular classes with the intent
within the channel's budget, the referee's separation gates hold under
scripted outages, and the frame error stays inside the margin of the
separation gate. One further flight of four vehicles confirms what a pair
cannot show — a partition that hides half the fleet, the shared radio budget
across four senders, multi-hop relaying, and passage lane capacity — and it is
flown at whatever real-time factor the host gives, with its separation,
channel and frame figures counted and its timing figures recorded as not
comparable. Before that flight's figures are taken, its per-vehicle tick in milliseconds
of simulation decides whether the delay relay above is needed.

## 21. Moving Obstacles: Doors And Bodies That Move Slowly

**Type:** perception and safety, general; not tied to a sensor. In the
discussion of 2026-10-19 (recorded 2026-10-24) the item stands behind items
33 to 35, and for a product the bodies that move (people) matter more than
the doors: when it comes back, the people first.

**Hard prerequisites:** item 17 stage 8, for the confidence of an occupancy
(its count of confirmations); items 17 and 18 are not otherwise needed.

**Validation environment:** Urban Circuit Practice 01 with actuated doors, a
materialization variant of the location as item 17's dark world and item
18's smoke are. The location carries no door today: its "door" names are
room tiles, and its world has no joint.

Proposed by the project owner on 2026-09-27. A door is the case to design
for: a solid, observable body that is still most of the time and moves
sometimes, slowly. What the vehicle must do with it:

- **A body that moves while the vehicle sees it is not written into the
  obstacle memory as a wall, and the vehicle does not collide with it.** Both
  at once: keeping it out of the memory must not mean flying into it.
- **Slow motion counts as motion.** A door closing over several seconds is a
  moving body, not a sequence of walls.
- **A body that stood still while the vehicle passed is an ordinary static
  obstacle.** A door closed and motionless on the way out is a wall in the
  memory, as any wall is.
- **The memory keeps the latest state it observed.** On the way back the door
  is open: the vehicle sees the opening and flies through it, and the memory
  holds the opening, not the wall it recorded before. That comes from
  observation, never from rewriting the memory from scratch.

**The memory keeps what is static and forgets only what is transient.**
Decided by the project owner on 2026-10-03, and it replaces item 17 stage
8's decay, which is switched off since that day and not to be used again
(specification K10). That decay forgot by age: a wall the vehicle stopped
looking at went the way of a trail, ten minutes after twenty confirmations,
and item 19's proof never closed over a memory that kept losing its walls.
Age says nothing about what a thing is. This item gives the memory two
classes instead:

- **Static** is what the memory holds by default, for the whole flight. Only
  a free ray through a voxel clears it, as now.
- **Transient** is what behaves as transient, by measurement: an occupancy
  that appeared where free space had already been observed, one that
  collected few confirmations and was gone at the next look, a body that
  moved between two scans, and the darkness or smoke a blind frame marks
  (item 17's K14, item 18), which is a statement about the moment and not
  about the place. Only the transient class fades, and by re-observation
  first.
- **Until this lands**, with the decay off, a transient that the vehicle
  does not look at again stays a wall, and the darkness K14 marks fades only
  by being seen through. That is the state the acceptance of this item
  starts from and measures.

**Why this is not items 17 and 18.** Darkness and smoke are unobservability:
the sensor looks and cannot see, and item 17 stage 8 writes that as a
prohibition that decays. A door is the opposite, fully observable and solid,
and what it adds is motion. What the stack already does, stated precisely:
a door that opens is cleared as soon as free rays pass through where it
stood (`miss_weight` and the Schmitt trigger of the memory, the mechanism
item 18 describes), and a door that closes is written by its hits, so the
last observed state of a door the sensor looks at again is already kept
without any rewriting. What is missing is the rest: nothing tells a body in
motion from a wall — a door swinging in view leaves its sweep in the memory
until later rays clear it, and item 17 stage 8's decay and confidence only
shorten that — and nothing in the collision validation or in the braking
contract knows that an obstacle can come towards the vehicle: both assume a
static world, so a body closing on the vehicle is met with the stopping
distance of a wall.

Stages, as seen on 2026-09-27:

- **Stage 0.** The door variant of the location and the measurement of what
  the stack does today: a door closed on the way out and open on the way
  back, a door moving while the vehicle approaches, a slow one; the smear it
  leaves in the memory and how long it lives, the replacements of the route,
  the minimum distance to the moving body, and collisions.
- **Stage 1. Motion in the evidence.** A voxel that turns occupied and free
  again within seconds while the sensor keeps looking at it is moving, and
  so is a cluster of occupied voxels that shifts between scans. Moving
  evidence goes to a short-lived layer of its own and not into the
  persistent memory; a body that stops for long enough becomes an ordinary
  occupancy. The layer is measurement, decays, and closes nothing it does
  not observe.
- **Stage 2. Avoidance.** The moving layer enters the collision validation
  and the braking contract with the space the body can sweep over the
  horizon, bounded by the speed measured for it, so that a closing body is
  met at the distance its closing speed demands. The exit guarantee holds: a
  body that moves onto the vehicle's own position does not freeze it.
- **Stage 2a (weighed on 2026-11-05, after stage 2 is flown). The swept
  space narrowed by the body's measured velocity.** The field's usual
  answer to other agents is a track and a predicted path (multi-object
  tracking, a constant-velocity or a learned prediction). Stage 2's swept
  space, bounded by the measured speed in every direction, is the
  prediction the invariants allow without a model of intent; where it costs
  speed (a body walking away is met as if it could turn back at once), the
  sweep is narrowed along the velocity the scans measured, with the turn
  the body could make over the horizon kept inside it. A measurement, as
  every other layer: no track outlives its evidence.
- **Stage 3. The door flown out and back.** Closed on the way out, open on
  the way back: the route through it is found from what the vehicle saw last,
  with no reset of the memory.

The navigation invariants hold throughout: unknown space stays free at no
penalty, the only prohibitions are measurements, and nothing keyed on the
vehicle's history or on a configured zone is a rule.

### Measurement And Completion

Measure, per flight: the moving evidence detected against the truth of the
doors' motion; the occupancy the memory kept from a moving body and how long;
the route replacements it caused; the minimum distance to a moving body; the
stopping margin against its closing speed; and collisions. Complete when, on
both profiles, five flights through the door variant reach the goal in truth
without a collision, a door moving in view leaves no occupancy older than
the stated decay, and the out-and-back door flight takes the open door on the
way back in every one of five.

### The Thermal Core As A Reader Of Moving Bodies (proposed 2026-10-29)

Proposed by the project owner on 2026-10-29: the bodies that move in a
place where the vehicle flies are mostly warm (people, animals, running
vehicles), and the thermal core the stack carries since item 32 (K39,
K49: a Lepton-class core, 160 x 120 at 57 degrees, 9 Hz) reads them as hot
pixels. The proposal reads "warm" as "moving" in a first iteration: a
warm body is not written into the persistent memory as a wall, either kept
out of the memory or written as a class of its own (a "heat body"), never
as an ordinary obstacle.

Weighed on 2026-10-29, and taken up as the first source of evidence for
stage 1 (the moving layer), with the proposal's own limits stated:

- **Warm is a strong hint of a body, not a measurement of motion.** A
  radiator, a lamp, a wall the sun warmed and a parked car with a hot
  engine are warm and still; a door, a cart and a cold vehicle move and are
  not warm. So the core's hot pixels do not decide motion by themselves:
  they say "a body that may move stands there", and the motion itself is
  measured as stage 1 says (an occupancy that appears in observed free
  space, a cluster that shifts between scans, a voxel that turns occupied
  and free again within seconds). The core raises the evidence to the
  moving layer at once, before the shift is seen, which is what a body
  walking towards the vehicle needs; the layer's decay and re-observation
  rules are the same for a warm body and a cold one.
- **A warm body is never left out of the collision validation.** Keeping it
  out of the persistent memory (so that a person who walked past leaves no
  wall) is the point; flying into it is not: the moving layer enters the
  braking contract and the collision validation with the sweep the body
  can make (stage 2), and item 32's standoff ball is the shape of that
  prohibition already in the code (K49: a ball round the range point,
  observed unobservable, carved only by the core's own look). A person
  differs from item 32's source in that the ball must move with the body
  and die with it: the heat marks of a body that left are cleared by the
  next look at the place (I2), not kept until a free ray carves them.
- **What the core gives for nothing:** the range (the pair's hits in the hot
  cone, the lidar's hits without the weak returns, the body's apparent
  size for a body of a known class: a person about 0.5 m across, K49's
  size rule with another constant), the bearing fix over the vehicle's
  motion, the event on the mission's words (`HEAT_SOURCE`'s line, with a
  class), and the overlay. What it lacks: the field of 57 degrees (a body
  beside the vehicle is unseen; the lidar and the ring see it as a body
  without a class), and the temperature threshold of K49 (30 K over the
  frame's median) set for a 500 K source, which a person at 305 K against
  a 288 K room does not reach: the reader needs a second, lower threshold
  for bodies, measured on the rig against the warm walls of item 32's
  signature (311 K).

So the stages gain one step: **stage 1a, warm bodies on the rig and in the
location** (a walking body model at 305 to 310 K, its signature at 2 to
20 m against the warm wall, the threshold with a 20 percent margin), and
stage 1 takes the core's class as evidence beside the shift between scans.
The invariants hold: the class is a measurement of the frame, no list of
kinds, no zone, and a warm body that stands still for long enough becomes an
ordinary occupancy as any body does. The acceptance adds a walking body to
the door variant: five flights past a body that crosses the route, no
contact, no occupancy of it older than the stated decay, and the mean
speed of R3 kept.

Shipped in [v0.8.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.8.0) on 2026-11-20: stage 1a, 1, 2 for warm bodies, done on 2026-11-17 (the goal of 2026-11-05,
part 1; specification K64, K65, K66, F23; the flight code of 6c42a8b9).
The item stays open: stage 2a, stage 3 (the doors) and the cold bodies'
acceptance are not done.

**The look at an unread body's place, done on 2026-11-23** (the goal of
2026-11-20, part 1; specification K66 and K87; the flight code of 35436008).
Shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) on 2026-12-06. v0.8.0 shipped with a body taken off
by a clock where no sensor had looked: read from 5.4 m, a body walked aside
out of the thermal core's 57 degrees beyond the pair's reach, was no body 5 s
later, and came back unread (r4017, the stopping margin -0.47 m).

- **Measured first** (`tools/unlooked_bodies.py`, by the truth): over the 24
  meetings kept from 2a2541c7 the clock took 33 bodies off within 10 m while
  a turn of the heading would have shown their place, every one on the
  camera set, the place aside of the core's frame for 159 of the 169 s they
  stood unseen.
- **The rule** (K66): the stand's time stands still while a look the vehicle
  can still have is outstanding, by one measure
  (`ObstacleMemory3D::lookOutstanding`): its rays' beside the place, the look
  round a surface, and the turn of the heading where that would bring the
  body's upper half into the core's frame, which rides with every scan.
  Proven by a record before the flights: r4061 on the old code took 6 such
  bodies off, its bag through the new memory none.
- **The look** (K87): the heading turns to the nearest such place, in flight
  only as far as keeps the motion inside the pair's field, at rest and in a
  stationary hold straight to it; the speed law is not touched.
- **The ladder** (r4062 to r4076) changed the rule twice. A place held "until
  looked at" whatever the geometry kept a vehicle 12 s before a place whose
  foot lay 3 degrees under the frame (r4064: the frame asks for the upper
  half) and 17 s against a ceiling over a place no turn could show, where the
  hover's drift carried a rotor into the ceiling (r4066, a contact: such a
  place is given to the time, as before; and a hold, which had never turned
  its heading, turns to the place).
- **Accepted** on 35436008 (specification A14): the eighteen meetings r4077
  to r4094 without a contact, the stopping margin positive in every one
  (+0.08 to +2.84 m; 17 of 18 on 2a2541c7), no body taken off with a look
  outstanding, no stale trace cell, no stand over 2 s before such a place;
  the Urban five and five r4095 to r4105 without a contact or a failed
  check, 1.350 m/s on the stereo set and 2.334 on the lidar (1.394 and 2.310
  on 2a2541c7).

What stands: a body is read by the thermal core's marks, with a cluster or
without one, and stands where the marks are, one body a group of marks;
where the pair returns nothing of a body the core sights (beyond the
pair's depth), the body is laid by its apparent size, a mark that is no
occupancy, and farther than 10 m from the vehicle it is the planner's law's
alone. A body no scan shows is unseen until a scan has looked at the whole
column it stood in, for the stand's 5 s at most; within 10 m of the vehicle
those 5 s do not run while a surface the memory holds hides where it stood
(since 2026-11-20: a body sighted across a room and gone up its passage was
no body when the vehicle turned into the passage, r3944). The planner's law
keeps 0.9 m between the vehicle and a body's envelope (0.6 m until
2026-11-20: over a head at the planner's level the vehicle flew on, r4005).
The place kept for a body
is a person's reach wider and that and a cell taller (0.75 m over a head),
a person's walk in the sweep's time wider on every side while its walk is
not measured, standing still while the reading stays within it, and carried
along the velocity once the walk is measured; within 10 m of the vehicle it
reaches the vehicle's way out, so that the vehicle has risen to the level
over the body before the body comes, and it never lies within a metre of
the vehicle nor behind the plane 1.5 m before it (the way out). A cluster
seen to step without the class is swept and hands the planner no body. The
planner's law is owed to the worst place a body may stand in; a climb and a
route that leads away from the body owe it nothing. A standing body is an
occupancy like any, answered for by the clearance laws. A column that
stands occupied for longer than the tallest body is a surface and never
the layer's: the wall a warm body stands by stays a wall.

The measurement (the stopping margin against the closing speed, by the
truth, `tools/body_encounters.py`; three flights a scenario and a set on
one commit, 81a31584, r3797 to r3819): positive in all eighteen meetings.
The camera set: the oncoming body +0.26, +0.98, +1.06 m, the one from the
side +0.11, +1.62, +2.94 m, the crossing one +0.85, +0.92, +0.56 m, 1.19 to
1.36 m/s. The lidar set: the crossing body +0.99, +1.05, +0.74 m, the
oncoming one +0.05, +0.40, +0.89 m, the one from the side +1.72, +2.29,
+2.05 m, 1.92 to 2.30 m/s. No contact, no trace of the body older than the
layer's life, every mission ended; two ordinary lidar flights read no body.
The two commits before flew the same eighteen meetings positive (4aa7c41a,
r3712 to r3731: +0.36 to +2.11 m; 8ddab0bf, r3753 to r3772: +0.43 to
+4.33 m) and the same acceptance (r3732 to r3752, r3773 to r3792).

Flown again on 2026-11-19 and 2026-11-20 on the flight code of c812a502 (the
acceptance before the release; r3939 to r3944, r3980 to r3991): no contact,
no trace older than the layer's life, positive in seventeen of the eighteen.
The lidar set: the crossing body +1.20, +0.50, +1.48 m, the oncoming one
+0.43, +0.31, +1.04 m, the one from the side +0.63, +3.47, +1.88 m, 1.84 to
2.11 m/s. The camera set: the crossing body +1.36, +0.78, +0.81 m, the
oncoming one +0.39, +0.31, +0.83 m, the one from the side +0.78, +0.66 and
-0.33 m (r3944: the closest approach 0.69 m with a gap of 0.38 m; a body
that came back from outside the core's field while the vehicle had come down
to its goal beside the body's corridor, the register's row on a body met from
outside the fields), 1.17 to 1.41 m/s.

Flown again on 2026-11-20 on the flight code of 2a2541c7, after two repairs
the meetings asked for (a body a surface hides stays read within 10 m,
14519f54; the law keeps 0.9 m to a body's envelope, 2a2541c7): r4010 to
r4019 and r4021 to r4031, no contact, no trace older than the layer's life,
positive in seventeen of the eighteen. The lidar set: the crossing body
+0.81, +0.99, +1.44 m, the oncoming one +0.63, +0.36, +0.76 m, the one from
the side +4.19, +1.99, +0.41 m, 1.84 to 2.23 m/s. The camera set: the
crossing body +0.55, +0.86, +0.64 m, the oncoming one +0.46, +0.84, +0.25 m
(r4013 to r4015, whose checks carry the failing lines of a checkout edited
beside them; flown again as r4029 to r4031: +0.78, +0.34, +0.84 m), the one
from the side +1.00, -0.47 and +0.37 m (r4017: the pass 0.67 m off with a
gap of 0.45 m; the body had left the core's field in the open and was taken
off by the stand's 5 s; the register's row, not repaired before the release
by the owner's decision), 1.09 to 1.38 m/s.

The wall by a standing body (`tools/wall_by_body.py`; a warm body standing
0.15 m from the corridor's wall on the ordinary route): the lidar set's
wall whole (r3794, r3796); the camera set's with a hole 1.5 m wide at the
body's height after the pass on the flight code of 01107340 (r3793) and
whole on 81a31584 (r3795).

The acceptance (r3820 to r3839, the same commit): five counted flights a
set past the crossing body, no contact, the goal acknowledged 0.14 to
1.84 m from it by the truth, no trace older than the layer's life, the
margin +0.73 to +1.08 m on the camera set and +0.32 to +1.59 m on the
lidar; the mean speed 1.267 m/s on the camera set against 1.433 without
the body and 2.019 m/s on the lidar against 2.321 (R3's floors 0.93 and
1.82, its targets 1.16 and 2.28). The ordinary five and five read no body.
The render bag of the camera flight r3820 is kept in
`log/tools/wbsm/part1/render_bag_r3820`.

Open ([technical_debt.md](technical_debt.md), "Planning, Execution And
Control"): no retreat without a route (a vehicle the law has stopped at a
body's height stands there when no way over the body or away from it is
certified); a body that comes from outside every field of the camera set
is answered by the level kept over places alone; the range of a body laid
by its size steps by metres between scans; the lidar set reads the floor
behind a far body as a second one now and then; a warm body that stands is
the layer's until it has stood five seconds under the sensor's eye, and on
the camera set, which passes it sooner, it is unknown again once the
vehicle has looked away; the memory's integration costs a third more
(K53); the doors (stage 3) and the cold bodies' acceptance.

## 22. Passive Navigation Without Illumination: Thermal-Inertial

**Type:** sensing and localization, general.

**Hard prerequisites:** item 18 stage 3 for the thermal channel, and item 17
stage 8 for darkness as observed unobservability.

**Validation environment:** Urban Circuit Practice 01 in total darkness, item
17's dark world with the carried light absent, and a thermal materialization
of the location (below).

Decided by the project owner on 2026-09-27. Item 17 flies the dark on a
carried light, and without it the camera vehicle cannot place itself: its
estimator sees nothing, falls silent within a second, and what remains is a
few metres of retreat on the IMU. A light of another colour — infrared,
ultraviolet, a projector of active stereo — is the same thing as the lamp: it
emits in order to see. This item teaches the vehicle to fly in total darkness
with **no illumination of its own at all**.

**What may emit.** Nothing that lights the scene. The time-of-flight sensors
stay, as the project owner's stated exception of 2026-09-27: they emit short,
low-power, eye-safe infrared pulses to measure a few metres, and they are the
vehicle's bumper in the dark. No lamp, no infrared or ultraviolet illuminator,
no pattern projector.

**What sees without emitting.** A visible camera in total darkness receives
no photons, and no algorithm recovers a scene from nothing; that is physics,
not difficulty. The passive sensor that works there is the long-wave infrared
(thermal) camera: surfaces emit their own heat radiation, which it images in
total darkness and through smoke. Item 18 stage 3 brings that channel to the
vehicle; this item makes it the one the vehicle localizes and perceives on.
What it costs, to be measured and not assumed: indoor surfaces often sit
within a few degrees of each other, so the images are of low contrast and the
features few, the thermal counterpart of a textureless wall; the resolution
is low (160 x 120 to 640 x 512); and the cameras calibrate on a shutter that
drops frames for a fraction of a second. In the simulator a thermal camera
sees only the temperatures objects are given, so the location needs a thermal
materialization, and how realistic its temperatures are is part of what the
item has to state.

Stages, as seen on 2026-09-27:

- **Stage 0. The thermal world.** Temperatures assigned to the location's
  surfaces in a realistic indoor range, with the low contrast that implies;
  the thermal camera's view measured against truth: features per frame,
  contrast, the stretches with nothing to track.
- **Stage 1. Thermal-inertial odometry (TIO).** The stereo MSCKF of item 16
  on thermal frames: a tracker on radiometrically normalized images, the
  shutter's dropped frames handled as the stream's holes are, replayed
  offline on recordings before any flight.
- **Stage 2. A range for the braking contract.** Thermal stereo depth, with
  the time-of-flight ring as the near bumper: the confident range in total
  darkness is measured and the contract flies what it admits.
- **Stage 3. Relocalization against its own map**, as the visual estimator
  does since item 19 (SLAM in the broad sense), on the thermal depth.
- **Stage 4. Flights in total darkness** with nothing lit: the point-to-point
  mission on the thermal set and the time-of-flight ring.

The navigation invariants hold throughout, and darkness keeps item 17's
meaning: for the visible cameras total darkness is observed unobservable, and
what this item adds is a sensor for which it is not.

### Measurement And Completion

Measure, per flight: the thermal features per frame and the stretches without
them; the estimate's error against truth and its drift over the path; the
confident range and the speed it admits; the minimum distance to true
occupancy; and collisions. Complete when five flights of the point-to-point
mission in total darkness, with no illumination and the time-of-flight
sensors the only emitters, reach the goal in truth without a collision; the
mean speed they fly is recorded as this sensor set's figure.

## 26. GPU Offload

**Type:** decision, recorded 2026-10-09: not now, not before a target
onboard computer exists.

**Hard prerequisites:** a target board, whose measurements decide.

On the GPU today runs the MPPI rollout alone, and it is the smallest part of
the planning tick. On the CPU: the stereo matching (SGM, two threads, 1.4
cores at 7.5 Hz: [resource_budget.md](resource_budget.md) says its place on a
vehicle is a GPU or a depth accelerator, and the container's OpenCV is built
without CUDA), the ESDF (three passes in the worker pool, then uploaded as a
texture for MPPI), the swept-body collision checks of the horizon assembly
(what dominates the tick, [performance.md](performance.md)), the VIO's
feature tracker (part of 0.53 cores), the obstacle memory's ray tracing (0.6
to 0.8 cores), the lidar-inertial registration (40 to 51 ms) and the D* Lite
planner (its whole 150 ms budget, a setting).

Why nothing moves now:

- On the workstation nothing on the CPU fails a requirement: the flights pass
  at their speeds, the onboard processes take 2.7 cores at p50 and the
  planner's budget is a configuration, not a shortage.
- The gain only matters on an onboard computer, and one of the Jetson class
  has a GPU several times weaker than the RTX 3060 that shares memory with the
  CPU: moving work blindly moves the shortage.
- Another stereo matcher gives another depth, and the confident depth of 6.4 m
  the braking contract stands on is re-measured with it.

The order when a board exists: the stereo matching first, through a ready
library (NVIDIA VPI on a Jetson), which frees a core and a half with almost no
code of the project's; then measure on the board what is the bottleneck; only
then the ESDF and the collision checks, which are the project's own CUDA and
real work. For the ESDF a ready alternative exists, nvblox (NVIDIA's GPU
TSDF and ESDF), which would need a layer of the project's own for the
unobservable state (F6); only if the board's measurement asks for it
([design_questions.md](design_questions.md)). The D* Lite planner, the memory's ray tracing and the lidar
registration stay on the CPU.

## 27. Readiness For A Real Vehicle

**Blocks 3 and 6 done (2026-11-04, the goal of 2026-11-02, part 4):** the sensor set's mounts in one source (K61), the whole stack recorded and replayed (K62; the replay's contract not met, the measures in K62 and the register). The item stays open for what needs the board.

**Type:** new capability, deferred. The project owner on 2026-10-09: no
vehicle is coming soon, so nothing is adapted to hardware yet; the safety
block is recorded here so that it is the first thing done when one is.

**Hard prerequisites:** block 1 can be built and flown in the simulator
today; everything after it waits for hardware.

What carries over as it is: the onboard nodes (the obstacle memory, the
planner, MPPI, both estimators, the offboard) read no truth from the
simulator and have no dependency on Gazebo in their logic; `stereo_depth_node`
takes plain `sensor_msgs/Image` (the launch starts its Gazebo variant); the
IMU comes from PX4 over uXRCE, not from Gazebo; a real clock synchronisation
with PX4 exists (`Px4RosTimeMapper`) and is switched off; the sources carry
no x86 instructions; the way home, the light's judgment and the blind descent
do not depend on the simulator.

### Block 1: Safety

The one block that blocks any flight with people near, and the one that can
be closed in the simulator:

- **The pilot has no priority.** `mppi_offboard_node` arms and enters offboard
  by itself and resends both every 2 s (`auto_arm`, `auto_offboard`): a pilot
  switching the mode is switched back, a vehicle that PX4's failsafe landed
  and disarmed is armed again. A real vehicle needs the pilot's mode to win
  and arming to come from the pilot.
- **No reading of the radio and the kill switch**; of PX4's status only
  "armed" and "offboard" are read, its failure flags are ignored.
- **A defect in the planner-loss branch**, in the simulator too: the branch
  that holds the vehicle when the planner's heartbeat is lost returns before
  the tick publishes `OffboardControlMode` (`controlTick`), so the offboard
  stream stops, PX4 leaves offboard within its `COM_OF_LOSS_T` and its own
  failsafe acts before the branch's landing after 5 s. Repaired on
  2026-10-09: the mode is published before the branch returns.
- **No nominal landing and disarm**: a mission ends in a hold at the goal.
- **No operator's commands**: stop, land, home, a new goal.
- **The main battery is not read**; no geofence; the loss of the radio and of
  the link are not handled.
- **No PX4 parameter set for a real vehicle**: the simulation's switches the
  supply check off (`CBRK_SUPPLY_CHK`) and the data-link loss reaction off
  (`NAV_DLL_ACT 0`, `scripts/px4_parameter_runtime.sh`).

### Block 1 built and flown in the simulator (2026-10-11 and 12)

Every point above is answered (f3e25734; specification K29 to K32, K34 and
the amended A9):

- **The pilot's authority** (K29): the stack never arms the vehicle and
  never switches its mode; the offboard's auto-arm, auto-offboard and the
  resends are gone. In the simulation an evaluation pilot
  (`scripts/sim_pilot.py`) puts each vehicle in offboard and arms it once,
  with the commands a radio or a ground station sends, and plays a schedule
  of the pilot's and the operator's actions (`PILOT_EVENTS`). A mode the
  pilot chooses or PX4's failsafe wins; the offboard reports
  `AUTOPILOT_CONTROL` (released by the pilot, a failsafe or the autopilot's
  landing; resumed; terminated; disarmed) and never answers it.
- **The radio and the ground station** are read from PX4's failure flags and
  reported (`RC_LINK`, `GCS_LINK`); PX4's own reaction acts.
- **Every mission ends landed and disarmed** (K30): after the goal or the
  return the vehicle holds its position and descends until PX4 lands and
  disarms it; the mission check asks for `MISSION_LANDED disarmed=true`.
- **The operator's commands** (K31) on `/drone_city_nav/operator_command`:
  stop, land, home, goal X Y Z.
- **The main battery** (K32): PX4's battery status weighed against the way
  home with the return's margin (K11); a drained simulated battery turns
  the vehicle home (`MAIN_BATTERY_DRAIN_S`).
- **A PX4 parameter set for a real vehicle** (K34):
  `drone_city_nav/config/px4/real_vehicle.params` with
  [px4_parameters.md](px4_parameters.md); a geofence is in it as an example,
  which PX4 evaluates on a global position a GNSS-denied flight does not
  have.

The injections, one flight each on f3e25734:

| Injection | PX4 | The stack | End |
| --- | --- | --- | --- |
| The pilot's Hold (r1318) | refused: Hold needs a global position | nothing to answer | flew on |
| The pilot's Position mode with a radio (r1326) | POSCTL in 36 ms | released, pilot | held by PX4 |
| The pilot's Land (r1319) | AUTO_LAND in 0.1 s | released, autopilot's landing | landed |
| The pilot's kill (r1320) | disarmed in 60 ms | terminated, never armed again | fell |
| The radio's loss (r1321) | its failsafe, AUTO_LAND in 0.6 s | RC_LINK lost; released, failsafe | landed |
| The operator's stop, then a goal (r1322) | offboard | still in 1.5 s from 2.3 m/s; the goal a new objective | flew to it |
| The operator's home (r1323) | offboard | the way home along the trail | landed 0.33 m from the start, disarmed |
| The operator's land (r1324) | offboard | the landing where it stood | landed, disarmed |
| The main battery drained over 300 s (r1325) | offboard | home at 130 s, the way home 180 s with the margin over the time left | landed 0.24 m from the start, disarmed |

Found on the way, none of them the stack's: a GNSS-denied PX4 refuses Hold
(it needs a global position), so the pilot's means there are the Position
mode with a radio, Land and the kill; the pilot's Land onto the staging
platform's edge left PX4's land detector without a landing for the rest of
the window (the vehicle held a quarter of its thrust on the edge); a goal
given straight at the start is sought through the unknown and the start's
room opens to the east, so the vehicle sought it far round, where the home
command retraces the trail.

### Later blocks, for when a vehicle exists

2. Build and launch: the package needs Gazebo to build (`gz-sim8`,
   `gz-transport13`, `sdformat14` in CMake) and the onboard and simulation
   targets are one; the image is x86 with CUDA architectures 75 and 86; there
   is no launch without the simulator and `use_sim_time` is set in every
   node and held by a contract test; the uXRCE agent is UDP only; MPPI keeps
   12 threads.
3. Sensors: the pair is configured by its calibration, distortion and
   rectification included (specification K33, run on EuRoC's 752 x 480
   pair offline), but there is no camera driver and the pair's stamps are
   taken as equal; no time-of-flight driver (64 zones in `gpu_lidar`'s
   layout, within 67 ms of the frame); the barometer, the light's charge
   and the camera's gain come from the simulator; no onboard control of the
   light; the lidar needs an organised 360 x 181 cloud without motion
   compensation (writing the compensation or adopting FAST-LIO2 is decided
   on a real recording, item 25); the extrinsics live in SDF, C++, YAML and
   Python at once.
4. Time and frames: the real clock synchronisation (`UXRCE_DDS_SYNCT=0`
   today, zero EKF2 delays, the 4 ms frame-to-IMU offset fitted in the
   simulator; before real cameras the frames' time offset and the
   camera-to-IMU extrinsics are to be estimated online, as OpenVINS and
   VINS-Fusion do); the map is anchored to Gazebo's spawn (origin 54, 54; the
   345 x 525 x 40 m grid of the Urban Circuit); the initial heading is a
   parameter. The sensors' synchronisation, moved here from item 44 on
   2026-12-18 (the owner's decision): one trigger for both cameras, stamps of
   frames, IMU and time-of-flight samples from one clock, the infrared strobe
   on the exposure; first PX4's own camera trigger (to be read in its
   documentation), then a microcontroller hub; an FPGA only for raw video.
   An open board that ties both sensors' exposure to every tenth interrupt
   of its IMU, with no hub, is described in
   [related_work.md](related_work.md) (read on 2026-12-26).
5. The vehicle model: every constant is fitted to the x500 in Gazebo
   (accelerations, lags, the body, the rotor drag 0.106, the yaw-rate lead
   marked to fit again); a real frame is identified by hand first. The
   airframe itself is open (specification V7): the x500 is where the model
   was fitted, not what the vehicle must be.
6. Checks before a flight: no CI, no HITL, no replay of the whole stack from
   a record; onboard logs without rotation; the bag without setpoints and
   commands; crash detection rests on Gazebo's contacts, and the trial's
   referee shares a class with the mission's logic.
7. Remote ID (read on 2027-01-01, [related_work.md](related_work.md),
   "Remote ID"): before a flight outdoors the rule of the country it is
   flown in is read, and where it asks for Remote ID a module is chosen
   from those PX4's guide names; the module is the autopilot's, and the
   stack does not change. One question stands open and is answered before
   the first such flight: a module broadcasts a position, and this stack
   flies without GNSS, so what is broadcast then, and whether the rule
   admits it, is not known.

### The arm64 Build (block 2, weighed on 2026-10-13)

Needed for any real vehicle but one on an x86 board: every flight computer
of the hardware registry is arm64 (the Jetson Orin and Thor, the VOXL 2, the
RK3588), and the x86 boards are the heavy ones, which a product made in
numbers weighs against (specification R6, [hardware_builds.md](hardware_builds.md)).

What already holds: the sources carry no x86 instructions (no intrinsics,
no `-march` or SIMD flags; checked on 2026-10-13); the image's base,
`px4io/px4-dev`, is built for amd64 and arm64 on Ubuntu 24.04
([PX4's container documentation](https://docs.px4.io/main/en/test_and_ci/docker.html));
ROS 2 Jazzy ships for arm64; and since JetPack 7.2 (June 2026) the Orin runs
Ubuntu 24.04 with CUDA 13, the image's distribution
([JetPack 7.2](https://developer.nvidia.com/embedded/jetpack/downloads/archive-7.2)).

What is missing, in order:

1. An onboard build without Gazebo. **Built on 2026-10-25** (the root goal
   of 2026-10-24, part 3): `DRONE_CITY_NAV_ENABLE_SIMULATION` guards
   `gz-sim8`, `gz-transport13`, `gz-msgs10`, `gz-common5`, `sdformat14` and
   `ros_gz_interfaces` and the targets that use them (the contact system,
   the truth adapter, the smoke relay, the Gazebo stereo process, the
   heading source, the crash node, the SDF voxelizer); the Dockerfile's
   `onboard` stage carries no Gazebo, and `tools/onboard_image.sh` builds
   the package in it with the option off and runs the unit tests
   ([build_and_run.md](build_and_run.md)): amd64: the image 2.35 GB with 0 Gazebo packages and CUDA 13.0; the package with the option off built in 6 min and its 154 unit tests passed (the seven CUDA ones on the host's GPU).
2. The Orin's CUDA architecture, 87, in `DRONE_CITY_NAV_CUDA_ARCHITECTURES`
   and a build against CUDA 13. **Built on 2026-10-25:** `75;86;87`; the
   onboard stage installs CUDA 13.0 (`cuda-compiler-13-0`,
   `cuda-cudart-dev-13-0`) and the MPPI's tests pass on the host's GPU from
   it; the development image stays on 12.6.
3. An arm64 image and the unit tests run on arm64 under emulation. **Built
   on 2026-10-25:** `tools/onboard_image.sh --arm64` (qemu-user-static,
   docker buildx, CUDA off): arm64 under emulation: the stage 1.75 GB (77 min to build, px4_msgs's generation the long part), the package in 1 h 2 min on 16 threads, its warnings a subset of the amd64 build's, 140 of 142 unit tests passed (139 at first; the estimator test's ctest timeout raised from 60 to 600 s, its 4.7 s running past a minute at the emulation's speed); the two left, the D* Lite repair's share of a 20 ms budget and the initial search's certification within its budget, assume the development host's speed and are not x86 dependencies, of which none was found.
4. The stack on recorded data on an arm64 board, the Orin Nano Super
   developer kit ($399, the registry's bench): the cores, the tick and the
   rollouts the GPU carries, measured; the first number the registry and
   item 28 wait for.

Steps 1 to 3 need no vehicle and no board beyond an arm64 machine; step 4
needs the bench board. An x86 board spares the port at a cost in mass.

### Calibration, Time Synchronisation And The Bench In The Loop (weighed on 2026-11-05)

Recorded at the project owner's word after a reading of what the field asks of
a real sensor set (a list of the skills hired for in 2026; a conference talk
on PX4 with ROS 2 and a GPU's stereo VIO, whose author names the IMU's noise
figures and the transforms as where a real vehicle's estimate goes wrong).
Blocks 3 and 4 gain four steps, none of them begun; the first three need the
sensors on a bench, the fourth the bench board alone:

- **The calibration as a procedure.** The pair's intrinsics, distortion and
  baseline, the camera-to-IMU rotation, lever arm and time offset, by a
  target (Kalibr or its equal), written into the one source of the mounts
  (`config/sensor_extrinsics.yaml`, K61) and the pair's calibration (K33); the
  time-of-flight ring and the lidar against the body likewise. The online
  estimate block 4 names (the frames' time offset and the camera-to-IMU
  extrinsics, as OpenVINS and VINS-Fusion do) is then read against an offline
  figure, not trusted alone. The procedure and its repeatability (the same
  figures from two sessions, within stated bounds) are the deliverable, not
  one set of numbers.
- **The IMU's noise by its Allan variance.** A recording of hours at rest,
  the white noise and the bias walk of each axis read from it, in place of the
  figures the simulator's imperfections carry today (K52: the VN-100 of the NTU
  VIRAL recording) and of the estimators' noise parameters; the same tool over
  the simulated IMU as its control (it must return what the model was given).
- **The time in hardware.** One trigger for the pair (its two stamps are taken
  as equal today), the exposure's midpoint stamped on the IMU's clock (a
  trigger line or PPS; PTP where two computers share the sensors), the
  residual offset measured against the calibration's; and the autopilot's
  stream at every sample on the board's own PX4 build (the DDS client's rate
  limit of K53, which `scripts/setup_px4_autopilot.sh` sets for the simulator).
- **The bench in the loop.** The stack on the bench board, the simulator and
  the autopilot's SITL on the workstation, the DDS link between them a real
  network: the tick, the transport and the onboard budget (K53) measured on
  the target computer in a closed loop, flights and all, before any
  autopilot hardware. It stands between step 4 of the arm64 build (recorded
  data on the board) and the HITL with a real Pixhawk; the vehicle's buses
  (DroneCAN for the light's driver and the peripherals, the radio) are listed
  with it.

The hardware a vehicle could be built from, what fits and why, and what it
costs: [hardware_builds.md](hardware_builds.md).

Order: block 1 in the simulator; the build split, the arm64 build and a
launch on recorded data; the bench in the loop; cameras on a bench, their
calibration, the IMU's Allan variance and the time in hardware; HITL with a
real Pixhawk; tethered flights in a net, manual first, then a hold, then a
short route. Months of one person's work; the first two steps cost nothing.

## 30. The Airframe's Size

**Type:** new capability, deferred; weighed on 2026-10-13 at the project
owner's question, no decision taken. The airframe is open (specification
V7) and the vehicle is meant to be made in numbers (R6).

**Hard prerequisites:** none for step 1; a chosen airframe class for step 2,
which item 27's hardware (the computer, the sensors) has to fit.

The x500, chosen at the project's start, is a development platform: 500 mm,
about 2 kg built, about 18 min of flight without payload. Half of every
flight runs within 2 m of a wall and a fifth within 1.5 m; at the narrowest
points flown a wall stands 0.47 to 0.88 m from the body's axis, where the
stack's body (0.55 m) and envelope (0.82 m) are already in evidence and the
clearance laws hold the vehicle slow. By a what-if on the same flights a
body smaller by 0.1 m would fly the cameras 16 to 23 percent faster and the
lidar 31 to 43 percent, an optimistic bound
([design_questions.md](design_questions.md), "Is The x500 The Right
Vehicle?").

The order:

1. The body the stack models against the airframe it flies: 0.55 m against
   the model's rotor tips at 0.39 m. The 0.16 m between them is today's only
   horizontal margin against the estimate's drift, so a horizontal
   allowance of its own (as K27 is the vertical one) comes first, then the
   body at its true size, then the camera and lidar series. The first tenth
   of a metre of the gain, with no new airframe
   ([technical_debt.md](technical_debt.md)).
2. An airframe class chosen with item 27's hardware: the computer and the
   sensors it must carry (the 220 to 320 mm class needs a computer of the
   VOXL 2's mass, [hardware_builds.md](hardware_builds.md)).
3. Its Gazebo model with its real masses, the sensors' included (they weigh
   nothing in the x500 model today), and its PX4 airframe: geometry, gains,
   hover thrust.
4. Every constant fitted to the x500 fitted again: the accelerations of the
   speed profile (V3), the lags, the rotor drag (0.106, K13), the yaw-rate
   lead, the tube's 0.075 s, the rest clearance (0.35 m), the lean law, the
   time-of-flight reflex's distances (K19), the body and the envelope, the
   landing speeds (K19, K30); the sensors' extrinsics, which live in SDF,
   C++, YAML and Python at once; the model's name in the scripts and the
   crash judge.
5. Every acceptance series and scenario again.

Size: step 1 is M (a design, a change and the series); steps 2 to 5 are L to
XL.

Complete when the chosen airframe flies the camera and the lidar series and
the light scenarios with no contact, its speeds measured against the x500's.

## 36. The Simulator Waits For The Onboard Loop: Deterministic Flights

**Type:** infrastructure of the simulation, deferred; weighed on 2026-10-24
at the project owner's question (why a host load of 15 to 20 percent voids
a flight, and whether the stack can live with a loaded host) and recorded
as an item at the owner's word. Not proposed for now: an L-sized work that
also removes what the acceptance measures today, unless the budget is
modelled (below).

**Hard prerequisites:** item 20 stage 0 (every period of the stack on the
simulation clock, K24; the autopilot in lockstep); K25 (a slowed flight
flatters the onboard budget, and what a relay would have to delay). Item
28's emulation of the onboard budget and the reserved core set of the
flights (A4) are the near answers to the same question and come first.

**Validation environment:** any; the point of the item is that the
environment of the host stops mattering.

Today the simulator runs at the wall clock's pace and the onboard nodes run
beside it: whatever the host does to the nodes, the world does not wait. So
a flight is a measurement of the host as much as of the stack, and the
verdict A7 (the real-time factor at the median, the sampler's gaps, the
poses' age) decides whether it counted. A host that slows the simulator
hands the stack a faster computer than the vehicle has (K25); a host that
stalls the loop crashes a vehicle that was not at fault (r720, r723). The
reserved core set (A4) narrows the host's share of the measurement; this
item would remove it: the simulator advances a step only when the onboard
loop has finished with the previous one, as the autopilot already does in
lockstep. Two flights with the same seeds then fly the same metres on any
host, under any load, as slowly as the host needs, several at once on one
machine, and in continuous integration.

What it costs, and why it is not proposed now:

- **The budget's honesty.** With the simulator waiting, the tick's 20 ms,
  the planner's 150 ms and the estimators' scan periods stop being
  deadlines: a slow computer flies as well as a fast one, which is exactly
  the flattery K25 names. The item is only acceptable with a model of the
  onboard computer in the loop: every node's measured wall duration on the
  reference host (or on the target board, item 27) becomes a configured
  age in simulated time, so that an estimate, a memory update or a horizon
  reaches its consumer as late as it would on board (the relay K25
  describes for item 15's four vehicles). The model's numbers are measured
  figures of the specification, kept against the host of record, not a
  parameter one turns down; and the acceptance's compute checks (the tick's
  and the planner's wall-clock figures, A7's justification) become checks
  of the model's inputs instead.
- **The mechanism.** A step controller over the world's control service
  (`/world/<name>/control`, which the GUI controller already speaks,
  `scripts/gazebo_gui_control.py`) advancing the world by the loop's step;
  an acknowledgement from every onboard node per step (the planning tick,
  the obstacle memory, the estimators, the mission monitor), ordered so
  that each step's sensor data is delivered before the nodes run; the
  sensors' rates (the lidar at 10 Hz, the pair at 7.5 Hz) and the
  autopilot's lockstep kept consistent with the step; the recorded flights
  of A11 unaffected (a recording is flown at real time by its own rule).
- **Size.** L: the controller, the hooks in five nodes, the budget model
  and its measurement, the acceptance rules rewritten (A1, A4, A6, A7, K25,
  the host's verdict), the series flown again on the new footing against
  the old. It is justified when the flights have to run where the host
  cannot be kept quiet (continuous integration, several flights at once, a
  weaker machine), or when item 28's budget emulation needs the computer's
  model anyway.

The order, if it is taken up: (1) the budget model alone, measured on the
reference host (the per-node wall durations as the specification's
figures) and applied as a relay at a real-time factor of 1.0, where it must
change nothing (the control that the model is honest); (2) the step
controller and the acknowledgements, flown at 1.0 and at 0.5 with the same
seeds, the flights compared metre by metre; (3) the series on both sensor
sets and the acceptance rules moved to the new footing.

This item is complete when the stack replayed on a recorded flight's bag
reproduces the flight's estimates within 0.05 m at the 95th percentile on both
sensor sets (K62's contract, `./tools/gates.sh --replay` on the kept bags: the
measure of the stack's own determinism, which the closed loop through the
autopilot cannot give; the owner's decision of 2026-11-05, in place of two
flights with the same seeds reproducing each other, whose seconds to part are
recorded as a figure without a threshold), the onboard budget is a measured
model in the loop whose removal is visible in the flight, and A7's verdict
is no longer needed for a flight to count.

**Measured on 2026-10-30** (the goal of 2026-10-29, part 2; code 20414079
to be4fa324; specification K53). Built, in order: (1) the onboard budget as a
measurement (`tools/node_budget.py`) and as a relay, `budget_relay_node`
(`BUDGET_RELAY=on`), which holds every output of the loop until it is as old
on the simulation clock as the host of record measured it at its consumer
(the ages in K53), the bytes untouched; at a real-time factor of 1.0 it
changes nothing: cameras r2456 to r2464 at 1.137 to 1.335 m/s and the lidar
r2467 to r2471 at 1.947 to 2.429, the ages the planner sees the base's, no
contact. (2) The step controller, `scripts/step_controller.py`
(`STEP_CONTROLLER=on`): the world starts paused and seeded (`gz sim
--seed`), the controller advances it 20 ms at a time (`STEP_MS`) and after
each step waits for the acknowledgement of every onboard node (the planner,
the memory, the offboard, the mission monitor, the estimator, the stereo
depth node; `StepAcknowledger` behind `step_ack_enabled`, off by default and
silent on the vehicle) and of the pilot, which acts inside the protocol. In
r2479 and r2480 the world moved only by the controller's steps (15100 steps,
0 runaways, 0 timeouts, the acknowledgements' median wait 22 ms, the planner
the slowest), at a wall speed of 0.34: the flight's window (`SMOKE_DURATION_S`,
wall seconds) then needs three times the clean one's.

Two flights with the same seeds (`tools/flight_diff.py`) do not fly the same
metres: before the controller, r2472 and r2473 parted at the arming (25.45
against 25.00 s, the pilot's timers and the free-running start); with the
world paused from the start and the pilot in the protocol, r2474 and r2475
parted at the climb (8.6 s; the depth returns of a step matched before or
after the next); with the depth node acknowledging and the world truly held,
r2479 and r2480 part at 9.0 s (0.15 m at 10 s, 1.0 m at 15 s, 9 to 20 m
from 30 s on): the pilot arms at the same 5.008 s, the estimator's first
healthy frames track 71 against 73 features, the memory's first accepted
scan is one frame earlier in one twin (2.526 against 2.658 s). What remains
lies inside a step: the order in which the step's messages reach the nodes
(DDS, best effort on the sensor paths), the memory's and the planner's worker
threads and the MPPI's GPU reductions, and the autopilot's own threads under
its lockstep. The item's criterion (within 0.10 m over a flight, Р2.4) is
not met after the two repairs the part allowed; the acceptance rules (A1,
A4, A6, A7, K25) stand as they were and the series fly as before. What the
controller gives today: a flight whose pace the host cannot change (the
world waits for the loop), with the budget relay keeping the loop's
latencies honest. Variants for the rest: an in-step order (every node
consumes the step's messages in one fixed order, which means the nodes read
their inputs through the controller, an L-sized rework of the transport);
a CPU MPPI engine with a seeded, ordered reduction (item 28's way A gives
it); the autopilot replayed from its own log instead of run (its lockstep is
not deterministic across runs). Recommendation: take the deterministic
flight up again after item 28's way A, on the lidar set first (its estimate
registers against the map and does not drift), with the in-step order as
the one remaining mechanism. Registered in `technical_debt.md`.

**Measured again on 2026-11-04 (the goal of 2026-11-02, part 4, on 528856ee):** The twins r2878 and r2879 (the lidar set, the CPU engine at 256 rollouts, seed 1, 20 ms steps) parted at 12.59 s and 32 m at most before the first repair, r2881 and r2883 at 13.10 s and 27 m after it; what parts them lies inside the nodes, not between the world and the nodes: the planner's ticks fall on the same grid and its noise is seeded by the tick, but at its first tick the estimate it reads differs by 1.3 mm and the reference speed by 14 percent (the memory's snapshot at the tick), and the single-threaded lidar-inertial estimate differs by 2 to 12 mm while the vehicle still rests, from the order its IMU samples and sweeps are read in. The item stays open, its criterion unmet; the in-step order of every node's inputs, which the step controller cannot give from outside (the estimators', the memory's and the planner's work runs on their own timers and queues), remains the way. The second repair, the lidar-inertial node's level and height observations applied in the order of their stamps before each scan (e3500bf5), left the twins r2884 and r2885 parting at 12.98 s (24 m at most over the 98 s both flew; r2884 ended in a contact, the register's row), so the criterion stands unmet after the two repairs the goal allowed and the item is closed by this record. Measured a third time on 2026-11-05 (5513d1c0, the estimators reading their inputs the same in a flight and in its replay, K62): r2902 and r2903 part at 12.99 s and 47 m at most; the lidar-inertial estimates stand within 6.6 mm of each other through the six seconds of rest, so what parts the twins is the planner's reading of the memory's snapshot at its tick, the in-step order the controller cannot give. A third repair on 2026-11-05 (eaae6e2a: under the step acknowledgement the planner reads the autopilot's samples a step after their stamp) left r2904 and r2905 parting at 12.85 s and 55 m at most; the planner's first tick still reads inputs apart (9.2 mm, 7.3 mm/s, the reference speed 0.01 m/s) at 5.02 s. Measured a fifth and a sixth time on 2026-11-05 after two more repairs: the vehicle model's noise. gz-sensors draws every sensor's noise from the process's one generator (`gz::math::Rand`, seeded by `gz sim --seed`), gz-sim runs the sensor systems' post-updates in parallel threads (`PostUpdateThread`) and the rendering sensors in another, so the draws interleave as the threads run and two flights with the same seed read different IMU noise: their autopilots' attitudes at rest were 1e-4 rad apart from the first sample (r2904 to r2907). Under the step controller every sensor's noise but the IMU's is now removed from the runtime models (`configure_imperfections.py --imu-noise-alone`, 25cf9d43 and 721723dd; the autopilot marks the noiseless barometer and magnetometer stale at rest, a line the flight check reads as the mode's). r2908 and r2909 then stand at 0.0000 mm of true position through seven seconds of rest, the autopilot's attitude 4.6e-9 rad apart from its first sample, and part at 13.22 s (24.8 m at most, down from 47 to 55); r2910 and r2911, recorded, show the autopilot's `sensor_combined` byte-equal over the first 553 samples, through the whole rest to 5.132 s (`tools/imu_twins.py`), while its attitude already differs: with identical inputs the autopilot's own state parts, its lockstep repeating neither between flights nor from a recording (the register's row on the autopilot on the bag), and the planner's first tick reads the memory's snapshot of one twin a step ahead of the other's (contact distance 0.247 against 0.144 m, the gaze rule motion against rest), the in-step order between the memory and the planner. The two part at 0.2 mm by 8 s and 44 mm by 13 s. Two more repairs on 2026-11-05, the planner's own in-step order: under the step acknowledgement the planner reads every stamped input a step after its stamp through one held queue under a mutex (the memory's snapshot, delta, latest scan and status with the autopilot's samples; bcf479b9), and its tick waits for its world and route lanes to be idle after the held inputs are read (e7666ae5): with the inputs held alone one twin's first tick still read a contact distance of 0.144 m and the other's 0.247, the world's two lanes building at the tick (r2912, r2913). r2914 and r2915 then read their first tick alike to the fifth digit (contact distance 0.15224 against 0.15220 m, the reference speed 1.73871 against 1.73870 m/s) with the true position equal to 0.000 mm through seven seconds, and part at 14.58 s: 0.1 mm at 8 s, 1.2 mm at 11 s, 39 mm at 14 s, 1.8 m at 16 s. What seeds the two is the autopilot's own state, apart on identical inputs from its first sample (its yaw rate 4e-6 rad/s apart at the first tick), amplified by the closed loop; no mechanism of the stack is left between the twins. Measured a ninth time on 2026-11-05 from the autopilots' own logs of r2914 and r2915 (pyulog): the autopilot's `sensor_combined` equal between the twins to 6.2 s and its EKF's states to 0.94 s, and the first message apart between the two the stack's own `vehicle_visual_odometry` at 0.604 s (the lidar-inertial level after the rest, 4e-6 rad apart). The seed is not the autopilot's state but the IMU stream the stack reads: the autopilot's uXRCE-DDS client polls a topic without a `rate_limit` every 10 ms (`UXRCE_DEFAULT_POLL_INTERVAL_MS`) and sends whichever of the 250 samples a second is current, so the stack read about 100 of them, and which sample passed each interval the order of the autopilot's threads decided: r2910 and r2911 read 60 of the 150 samples stamped by 0.6 s, their sets apart from the first tenth of a second (100000 against 96000 us). Since 2026-11-05 `scripts/setup_px4_autopilot.sh` gives `/fmu/out/sensor_combined` a rate limit of 1000 Hz in the client's `dds_topics.yaml`, so every sample passes, the lidar-inertial rest is 125 samples (half a second at 250 Hz) and the step controller waits for the stream at 4 ms. the twins r2916 and r2917 flown on 11d8c809 with every IMU sample through the bridge read the same samples (1246 by 5 s), levelled alike (the lidar-inertial estimate byte-equal to 2.9 s) and part at 14.75 s (40 m at most): the autopilot's EKF fuses its first barometer sample at 391142 against 391093 us of its own IMU time with every sensor input equal, the batching of its own threads, and its states part from 3.14 s **The criterion rewritten on 2026-11-05 (the owner's decision):** the stack's
determinism is the replay's contract, met on both sets since 2026-11-06 (the goal of 2026-11-05, part 0; K62): the lidar bag r2918 replays within 0.025 m at p95 (0.011 at the median over 1687 pairs, twice the same), the camera flights r2944 and r2945, flown on 1a3f9669, to 0.000 m at the median, p95 and maximum, twice each, after five repairs of the stereo estimator's and the replay's own order (the pressure's window, the choice among closed tracks, the depth registered on the frames' grid, the player's delay, the first step from the declared pose); `./tools/gates.sh --replay` is green on the kept bags r2918 and r2944, and the twins' seconds to part
are a figure without a threshold; the item stays open for the acceptance rules on the stepped footing (stage 3 of
its order).

**Measured on 2026-12-10: two flights at once on one host** (the goal of 2026-12-07, part 6, on 8b36feb2; a
measurement, no acceptance rule changed and nothing accepted by it). Shipped in [v0.10.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.10.0) on 2026-12-19. Two stacks do not hear each other when each
container has network and IPC namespaces of its own (`FLIGHT_NAMESPACES=private`: no network but loopback, a
private `/dev/shm`; proven on the ground with both stacks up) and each flies from its own checkout; each was given
a half of the series' cores (`FLIGHT_CPUSET=0-5` and `6-11`, three physical cores with both threads), the GPU is
shared. Urban, the flight to the goal; ten single flights as the base, then ten pairs started in the same second
(r5052 to r5093; `tools/flight_measures.py` prints every flight's row).

| the pair, each flight on its half | counts | the pair's simulated s a wall s | one serial flight | tick p50 ms: in the pair / alone on a half / alone on `0-13` | speed m/s |
| --- | --- | --- | --- | --- | --- |
| two lidar flights, free | 1 of 4 by A7 (factor 0.91 to 0.94 in three) | 1.82, 1.82 | 1.0 | 46.9 to 49.0 / 42.3 to 43.9 / 27.6 | 1.98 to 2.14 |
| two camera flights, free | 0 of 4 (factor 0.38 to 0.40 of the 0.8 asked for) | 0.78, 0.79 | 0.8 | 37.6 to 40.0 / 35.9 to 37.3, not counted either (0.43 to 0.46) / 22.8 | 1.32 to 1.38, one short of its goal in its window |
| a lidar with a camera flight, free (the camera flight outlasts the lidar's and flies about two thirds of its time alone) | 0 of 4 (lidar 0.96 and a pose 312 ms old; cameras 0.41, 0.45) | 1.32, 1.36 | 1.0 and 0.8 | lidar 48.5 to 48.7, cameras 35.8 to 38.6 | lidar 1.86 to 1.96, cameras 1.25 to 1.39 |
| two lidar flights, stepped | 4 of 4 by the controller's record | 0.61, 0.62 | 1.0 (a stepped flight alone: 0.32) | 35.1 to 36.2 / 33.4 to 33.7 / not flown | 1.95 to 2.31 |
| two camera flights, stepped | 4 of 4 by the controller's record | 0.40, 0.40 | 0.8 (a stepped flight alone: 0.19 to 0.22) | 27.1 to 27.8 / 27.2 to 27.5 / not flown | 1.34 to 1.44 |

No contact in any of the thirty flights of the tables (the ten singles, the twenty of the pairs) nor in the two camera singles flown after them; two camera flights at once hold 4.7 to 4.9 of the GPU's 6 GiB and no
allocation failed. **Two free flights on separate halves are not the same flight:** eleven of the twelve do not
count by A7, and the half alone is already another flight than the series' (the lidar's tick 42 to 44 ms against
27.6 at the median and 81 to 83 against 45.3 at the 95th percentile, its memory's integration 2.8 times longer,
the flight 10 to 21 percent slower; the cameras do not hold their factor of 0.8 on six threads even alone; asked
for 0.4, the factor being the run's parameter (K25), the camera flight alone on a half counts: r5094 on `0-5` and
r5095 on `6-11`, flown on 73a13d21, the factor 0.40 at the median in both, the tick 30.2 ms at the median and 57.0
and 55.9 at the 95th percentile, the oldest pose 52 and 60 ms, 1.342 and 1.445 m/s, the mission check clean; a
camera pair at that factor was not flown: the pair asked for 0.8 ran its halves full and gave 0.78 and 0.79
together, which a lower asked factor does not raise). The lidar's
pair would give 1.8 times the simulated seconds, of flights that do not count; the cameras' pair gives no more
than one serial flight. Not fit for the series nor for acceptance. **Two stepped flights are the flights they are
alone** by the controller's condition (eight of eight moved by its steps alone, the neighbour costs 0 to 6 percent
of the speed; of the loop's figures the planner's 95th percentile is 2 to 7 ms longer on the shared GPU, which the
world waits for), and a pair doubles the stepped footing's throughput, yet stays under one serial flight (0.61
against 1.0, 0.40 against 0.8): fit for ladders and probes on the stepped footing, not for acceptance, a stepped
flight being another flight than a series' one. A use would have to change A3 (two stacks at once, the quiet-host
gate not counting the pair's other simulator) and A4 (the neighbour not foreign, a half as a flight's set, no
comparison with a base on `0-13`); neither is changed. On the way the stepped footing was found not stepping
(r5065, r5066 at 0.010 of real time) and repaired: the controller no longer waits for the autopilot's stream,
which under a paused clock stands up to a whole step behind (K53; the register's row). The tables with every
flight, the bands of "the same flight" and the ground proof of the isolation: `log/tools/scm/part6/parallel.md`,
`base.md`, `isolation.md`.

## 37. Full Support Of The ModalAI VOXL 2

**Type:** new capability, deferred; recorded on 2026-10-24 at the project
owner's word after the reading of the compute gap and the builds without
CUDA (item 28, [hardware_builds.md](hardware_builds.md)): the VOXL 2 is the
board a backend without CUDA would be built for, as the support of a
possible entry into the United States government market (NDAA section 848,
the Blue UAS lists), where it covers the computer, the autopilot and the
cameras in one listed board of 16 g. The market is not set (specification
R6); this item says what the board would take, in full, so that the
decision is taken on a list and not on the backend alone.

**Hard prerequisites:** item 28 way B (the MPPI engine on Vulkan or OpenCL)
and its step 1 (how many rollouts the flight needs); item 27 blocks 2 to 6
(the build without Gazebo and for arm64, the sensor drivers, time and
frames, the vehicle model, the checks before a flight), which every real
vehicle needs and this board does not spare; item 26 or the camera's own
depth for the stereo matcher off the CPU. A VOXL 2 board ($1 250) for
everything past the host.

**Validation environment:** none in the simulator beyond what items 27 and
28 use; the board on a bench with recorded data first, then a vehicle of
its class (the Starling 2 Max's: 322 mm, 500 g, 500 g of payload).

What the board is, by the registry: a Qualcomm QRB5165 (one Cortex-A77 at
3.09 GHz, three at 2.42, four Cortex-A55; an Adreno 650 with OpenCL 2.0 and
Vulkan 1.1, its FP32 rate not found, about 1 TFLOPS a guess; 8 GiB shared),
PX4 on the board, ModalAI's own camera family on MIPI, 16 g. What the stack
is: ROS 2 Jazzy nodes, the autopilot over uXRCE-DDS on UDP with `px4_msgs`,
a pair of 1280 x 960 at 0.20 m configured by its calibration (K33), six
VL53L5CX on I2C, a carried light with a driver that reports, CUDA in the
controller alone.

The work, in three layers; what is checked and what is not is marked:

1. **The controller without CUDA** (item 28 way B, L to XL): the twelve
   kernels on Vulkan compute or OpenCL, parity tests against the CUDA
   engine on the same noise, built and tested on the host's GPU first (the
   RTX 3060 speaks Vulkan); then the rollout count the Adreno carries in
   the 20 ms tick (about 1 000 or fewer by the guess above) and the
   controller tuned at it, which item 28 step 1 prepares.
2. **The CPU**: four large cores come to roughly 2.5 to 3 Zen 3 cores
   against the onboard set's 3.4 to 3.8 (lidar) and 4.3 to 4.6 (stereo
   set) at p50 (hardware_builds.md, "The Compute Gap, Measured"): the
   stereo matcher off the CPU (the board's own depth server on its
   accelerators, if its depth is taken, or item 26), the controller's CPU
   share and the planner's budget revisited, the heavy threads pinned to
   the A77 cores (big.LITTLE scheduling, which the launcher's affinity
   masks do not know), the thermal behaviour of a 16 g board under four
   busy cores measured.
3. **The platform**, each point to be checked on ModalAI's documentation
   and then on the board, none checked yet (2026-10-24, from memory of the
   platform, not from the project's documents):
   - the operating system and middleware: voxl-suite with its modal pipe
     architecture (MPA); ROS 2 runs on it in ModalAI's containers; which
     ROS 2 distribution is supported, and whether Jazzy's `rclcpp` and the
     stack's messages build there, decides whether the nodes run as they
     are or inside a container of ours;
   - the autopilot link: PX4 runs on the board (voxl-px4) and talks to the
     applications through MPA; whether it carries the uXRCE-DDS client the
     stack uses over UDP to the same board is unchecked
     (hardware_builds.md); if not, an adapter from MPA to the stack's
     topics (the offboard setpoints, `sensor_combined`, the status and
     failure flags, the external odometry in);
   - the cameras: ModalAI's pairs come through voxl-camera-server as MPA
     frames, not `sensor_msgs/Image`, at about 8 cm of baseline against the
     0.20 m the speeds rest on (about 0.6 of the confident range,
     camera_perception.md): an adapter and a calibration, and either a
     slower vehicle by the braking contract or the stack's own 0.20 m pair
     on the board's MIPI connectors with sensors its drivers support;
   - the time-of-flight ring: six VL53L5CX on I2C need the board's I2C
     lines and a driver, or ModalAI's single PMD time-of-flight camera
     through an adapter with K19's reflex and K30's landing read against one
     unit instead of six;
   - the IMU (the board's own and PX4's `sensor_combined`, which the stack
     reads), the light's driver on the board's GPIO, the power budget.
4. **The parts around the board for that market**: the frame, motors,
   ESCs, radios and batteries checked against the buyer's rules; the lidar
   profile most likely not offered (Livox and Unitree excluded, an Ouster
   heavy and dear), so the VOXL 2 vehicle is the camera build.

What the board gives back: the autopilot, the computer and the cameras in
one listed board; a vehicle of a few hundred grams flying two to three times
as long as the x500; and, if its depth server is taken, the stereo matcher
off the CPU for nothing.

Size: the backend L to XL (item 28); the platform layer M to L; the drivers
and the identification M (item 27); months in all, against a Jetson, which
spares the backend and the adapters and needs item 27's blocks the same.
Without the board: the backend and its parity tests on the host's GPU, the
rollout series (item 28 step 1), the arm64 build (item 27 block 2); the
rest needs the board and ModalAI's documentation read.

This item is complete when the stack flies a point-to-point mission on a
VOXL 2 vehicle of its class with the camera profile, through the pilot's
authority and the mission's end as item 27 block 1 asks, the acceptance of
A1 flown on the vehicle itself, and every point of layer 3 is written as
checked, with what was adapted and what was taken from the board.

**Layers 1 to 4 on 2026-10-30, by the documentation read that day and
without the board** (the goal of 2026-10-29, part 3; closed by record under
K6). Sources: docs.modalai.com pages voxl-suite, voxl-px4, voxl-camera-server,
voxl-imu-server, voxl-vision-hub, voxl2-connectors, voxl2-camera-configs,
ros2-installation-voxl2, mpa, M0040, calibrate-imu, voxl2-linux-user-guide and
the product page modalai.com/products/voxl-2; the pages voxl2-datasheet,
ros2-on-voxl2, voxl-tof, opencl-guide, voxl-microdds-agent and voxl-gpio
answered 404 that day.

| Point | Done | By the documentation (2026-10-30) | Requires the board |
|---|---|---|---|
| 1. The controller without CUDA (item 28's step 3 since 2026-11-02, item 28 closed by record) | Way A (one body, the CPU engine, parity) and way B (the Vulkan engine, parity with CUDA 1.4e-6, ten flights; item 28) | The Adreno 650 is "1024 ALU" on the product page, no FLOPS given; Vulkan's version and `shaderInt64` not in the pages read | The rollout count the Adreno carries in the tick (the RTX 3060 carries 8192 in 10.8 ms); `shaderInt64`, or the hash in two 32-bit halves |
| 2. The CPU | The flight's core set takes a CPU list (`FLIGHT_CPUSET`, A4), so the A77 cores can be named; the CPU engine is not the controller for the board (0.39 ms a rollout) | "8 cores up to 3.091 GHz", 8 GB LPDDR5, 128 GB, 0.1 to 7 W, 16 g, 70 x 36 mm (product page) | The big.LITTLE numbering, the thermal behaviour under four busy cores, the stereo matcher's place |
| 3. OS and middleware | - | Ubuntu 18.04.5 LTS on kernel 4.19 (a console log on the user guide; the product page says 18.04, kernel 4.19); voxl-suite as a meta-package, releases `sdk-1.8.0` (SDK 1.8 the latest, 1.6.8 before); MPA on POSIX pipes with `libmodal_pipe`, services as systemd units; ROS 2 Foxy native (`voxl-ros2-foxy`), "for a newer ROS 2 version you must use Docker": the stack's Jazzy nodes run in a container of ours; `voxl-mpa-to-ros2` bridges IMU (`/imu_apps`, `sensor_msgs/Imu`), images (`sensor_msgs/Image`), `/tof_pc` (`PointCloud2`) and VIO (`/qvio`, `PoseStamped` or `Odometry`) | Whether Jazzy's `rclcpp` and the stack's messages build in that container on kernel 4.19; DDS between the bridge's Foxy and our Jazzy |
| 3. The autopilot link | The stack's path exists on the board: `voxl-microdds-agent` "connects ROS 2 to a PX4 instance on the board over UDP port 8888, which exposes `/fmu/...` topics" (topic names differ between SDK 1.6 and 1.8) | PX4 runs "as a Linux service on QRB5165" (voxl-px4), the product page says "on the sensors DSP"; SDK 1.8 carries PX4 1.18 (`voxl-dev-1.18.0`); VIO reaches PX4 as MAVLink `ODOMETRY` through `voxl-vision-hub` and `voxl-mavlink-server`; MAVROS and MAVSDK on UDP 14551 | The `px4_msgs` of PX4 1.18 against the stack's, the agent's rate and the versioned topic names (K-row on the `_v1` suffixes) |
| 3. The cameras | - | `voxl-camera-server` (HAL3) publishes MPA frames, preview "NV12 or RAW8"; stereo pairs OV7251 640 x 480 at 30 (M0015) or OV9782 1280 x 800 at 30 (M0113) with frame-sync pins, `independent_exposure`; the configurations C-01 to C-17 are fixed ("not mix-and-match"); the baseline is not on the pages read (the 8 cm of this item's first text stays unverified) | The pair's baseline and a calibration of ours (K33) at 1280 x 800, the frame adapter from MPA to the depth node's input, the braking contract at that baseline |
| 3. The time of flight | - | PMD M0040 (IRS1645, 224 x 171, 5 to 45 FPS, 850 nm, "indoors up to 6 m", 3 g) is EOL, the M0178 current; mutually exclusive with the stereo pair on the same connector group; published as `/tof_pc` | One forward unit against the ring of six: K19's reflex and K30's landing read on one unit; or the ring's VL53L5CX on the board's I2C (J3 I2C9/I2C10 and J5's, 1.8 V) with a driver of ours |
| 3. The IMU | - | `voxl-imu-server`, pipe `imu#`, `imu_data_t` (m/s^2, rad/s, `timestamp_ns` on `clock_monotonic`), `imu_sample_rate_hz` 1000; the product page says two ICM-42688-P, the calibration page one IMU ("IMU0") on VOXL 2; PX4's own IMU reaches the stack as `sensor_combined` through the agent | Which IMU the autopilot reads and at what rate over the agent; the vibration profile of the airframe (K52's figures came from a VN100) |
| 3. GPIO, the light | - | Numbered GPIOs on J3 and J5 (1.8 V CMOS) and on J6 to J8; J10 at 3.3 V (SPI or UART); the GPIO access page answered 404 | The light's driver on 1.8 V lines (a level shifter) and its reading (K29) |
| 3. The power | - | J4 +5 V +-5 %, about 6 A of in-rush; 0.1 to 7 W | The budget with the cameras, the light and the ring |
| 4. The parts around the board | - | Starling 2 (280 g, over 40 min, VOXL 2, three tracking cameras, a colour camera, a time-of-flight camera, PX4, $2 949.99) and Starling 2 Max (322 mm, 500 g, 500 g of payload, over 55 min, $2 999.99) in the registry | A buyer's rules (R6): no decision here |

Recommendation: a Starling 2 Max as the vehicle of the class (the board,
PX4, the cameras and the ToF in one listed airframe with the payload for the
light and the ring), and, before any board, a bench of recorded data (the
board's camera frames, IMU and `/fmu` topics replayed into the stack) to
settle the adapters; the register's row (c) names it.

## 39. Open Sky: The Hybrid Stack, Underground And Outdoors

**Type:** direction of the project, decided by the project owner on
2026-10-29: the vehicle goes outdoors, and the stack becomes a hybrid that
flies the cave and the open sky with one set of rules. The owner's figure
for the open sky's speed: 10 m/s at least, 20 m/s the aim, against the
2 m/s of the cave (R3); recorded as the open-sky profile's requirement in
the specification (R8), to be set as the cave's was, by measurement, when
the profile's first series flies. The location for such flights (found or
built) is a question of its own, stage 0 below.

**Hard prerequisites:** none for stages 0 to 2 (the simulator and the
parts in place); item 35 for the sensors' imperfections of stage 3; item
25's method for the drift of stage 4. The order against items 33 to 35 is
the owner's, when the item is taken up.

**Validation environment:** an open-sky world of its own (stage 0); Urban
Circuit Practice 01 keeps the cave's acceptance.

What the open sky changes: a satellite signal that is there, then gone,
then wrong (jammed or spoofed), against the cave's none at all; heights of
tens of metres over ground that the forward pair cannot see; kilometres of
distance, where 0.1 to 0.4 percent of drift is 10 to 40 m; and the speed.
What carries over as it is: the camera estimator with its health rules
(the declared dead reckoning, the ladder of failures, the rotors' drag,
the barometer for height), the relocalisation on the vehicle's own map,
the way failures are read (an external component fails, the vehicle
decides on its own measurements), the `gnss` profile and the autopilot's
fusion. What the open sky does not need: the dark, the smoke, the thermal
core's roles of items 17, 18 and 32, and most of the obstacle logic of a
corridor.

The stages:

0. **The location.** An open-sky world with ground, a few buildings and
   trees, kilometres across, in the simulator: a Fuel world or one built
   from the environment pipeline (item 11's materialisation), with a
   truth the mission check reads as now. Chosen by the same route as
   `environment_candidates.md` chose the cave worlds.
1. **The signal lost on the way.** A relay that drops GNSS in flight, as
   the smoke relay drops the frames; the `gnss` and `visual_inertial`
   profiles, exclusive today, fused at once with their frames aligned,
   so that the flight goes on when the signal goes; the drift over
   kilometres measured. Size S to M, all in the simulator.
2. **The signal lied to.** The relay walks the satellite position away
   slowly; the stack reads a steady disagreement with the estimator,
   stops trusting the signal and takes it back when it agrees again:
   deterministic, a measurement, no latch. The most valuable stage: an
   independent check of the signal's honesty. Size M.
3. **The sensors for height.** A camera looking down for the estimator (the
   forward pair at 30 to 100 m sees nothing near), the magnetometer back
   for the heading (`EKF2_MAG_TYPE` 5 today), a rangefinder down; a new
   vehicle model and the estimator tuned again. Size L.
4. **Absolute correction without the signal.** Terrain against a height
   model, or frames against an orthophoto, deterministic; or an external
   absolute source modelled as a noisy coordinate. Size L. The cave's
   correction without any external source is item 40 (the depth registered
   against the vehicle's own map along the way); the two share the way a
   correction is applied and bounded.
5. **The speed and the obstacles.** The braking contract on the pair's
   6.4 m gives about 2.4 m/s; the open sky asks 10 to 20. Either the route
   above the obstacles (the planner nearly idle) or a lidar of 40 m; the
   speed profile's ceiling (10 m/s, V3) raised with the airframe's
   envelope measured (item 30). Size L; this is where R8 is measured.

The signal's ways of failing, all of which the vehicle handles (the
owner, 2026-10-30), and all read by one measurement, the disagreement
between the signal and the estimator over time, never a latch:

| Variant | What the vehicle sees | Where it is flown |
|---|---|---|
| Lost | no fix, or a fix flagged invalid | stage 1 |
| Flapping | the fix lost and back every few seconds | stage 1 |
| Jammed | no fix, or a fix with a reported error of tens of metres | stage 1 (jamming is a loss with noise) |
| Degraded | an honest fix with a large, varying error (multipath, few satellites) | stage 2 |
| Spoofed, slow walk | the fix drifts from the truth at a walking pace, the reported error small | stage 2 |
| Spoofed, jump | the fix leaps tens or hundreds of metres at once | stage 2 |
| Spoofed, replayed or delayed | a fix consistent with itself but late, so its velocity and position disagree with the estimator's | stage 2 |
| Spoofed velocity or time | the fix's velocity or clock inconsistent with its own positions | stage 2 |
| Back but wrong | the fix returns after an outage at an offset | stage 2 |

The relay of stages 1 and 2 (`GNSS_FAULTS`, a list of these with their
times and magnitudes, the seed the run's) plays every one of them; each
has a mission check of its own (the vehicle arrives by the truth within the
rule, the signal distrusted and taken back at measured times) and the
acceptance of the stage flies them all.

Stages 1 and 2 are cheap, made of parts in place, and give the strongest
demonstration of the direction (the signal lost, jammed or spoofed in any
of the ways above, the vehicle knows it and arrives); stages 3 to 5 are a
second product of the size of the roadmap behind this one. The invariants stay: unknown space free, every
prohibition a measurement, no history latch, and the signal's trust a
measurement too.

This item is complete when the vehicle flies a point-to-point mission of
kilometres over the open-sky world through every variant of the signal's
failure in the table above,
arrives by the truth within the rule written for it, keeps the cave's
acceptance unchanged on the same code, and R8 is a measured figure.

**Stage 3, the magnetometer, done (2026-11-04):** the vehicle's magnetometer relayed by the camera process and
fused by the stereo estimate as a prior on its yaw (K60, roadmap item 40's record); the downward camera and the
rangefinder remain.

**Stage 3's camera looking down, a probe before any is built (2026-11-28, at the owner's word).** The question was
whether a camera looking down would let the estimate come home over the open sky, where the forward pair does not
recognise the places it comes back to (item 41). An evaluation camera was added to the model where the down
time-of-flight unit sits (640 x 480 over 90 degrees; no node reads it) and one loop without the satellite signal was
flown with it recorded (r4348, 1.6 km, every eighth frame of the 15 Hz clock, 1036 frames;
`tools/stereo_record_frames.py` with `RECORD_SENSORS=evaluation_down`). Read offline
(`tools/down_recognition.py`: keyframes a metre apart, ORB with orientation, a similarity by RANSAC): of the 18
keyframes that came back within 10 m of a place flown before none was recognised (3 inliers at the most), and of 225
pairs of places out of each other's sight 17 were accepted at 12 inliers and 6 at 30 (52 at the most). Two causes,
both the route's and the world's: the vehicle crosses its earlier track 9 to 12 m higher or lower than it flew it (a
scale of five to ten between the two views; within 3 m of height and 20 m of distance 6 of 35 keyframes are
recognised), and the park's ground is one grass texture laid as tiles, so that places a hundred metres apart are the
same picture. The camera is not built into the stack: in this world its look at the ground proves nothing and
would close loops wrongly. What would answer the question is ground that is not tiled: a recorded aerial set with a
camera looking down (item 51), or a world whose ground no two places share (item 63). Stage 4's absolute correction stays the
way to 2 m at a goal never seen before (the register).

**How a goal over the open sky without the signal is judged (2026-11-28, the owner's word; R2, K95).** The stereo
estimate's published sigma was its filter's covariance, 0.03 percent of the path, while the estimate stood 0.34
percent of the path from the truth at the median: it now carries half a percent of the path flown with no absolute
position, and a flight that reads no fix at all has every goal judged within two sigma plus the capture radius, as a
flight whose signal a fault takes already was. Three loops flown on it (r4349 to r4351, 1.6 km each, 1.52 to
1.62 m/s): the goals 1.05 to 9.90 m from the truth against 7.3 m allowed at the first, 12.9 at the second and 18.1
to 18.4 at the third, no check failed; the acceptance after them 1.375 and 2.342 m/s (r4353 to r4362), no contact.
The vehicle is no nearer its goals for it; it no longer says it is.

**Stages 0 to 2 done (2026-11-01, the commits 8c3c4974 to 2d6a5f1c):** the
open-sky world `open_sky_baylands` (the autopilot's baylands park as a
fixture of the environment pipeline, its truth grid at 0.5 m, the
point-to-point scenario of three goals 500 to 700 m apart, 1.6 km, drawn by
`tools/open_sky_scenario.py`); the `hybrid` localization profile — the
visual-inertial estimator reading the satellite fixes through the
autopilot's adapter, every fix read against the estimator's prediction for
one measurement of trust (`gnss_trust.hpp`: agreeing while inside every
gate, trusted once the agreement has lasted 5 s, ended by one disagreeing
fix or by half a second without a fix, back after the window again, nothing
remembered), the fix fused as an absolute position while trusted; the
simulation's fault relay (`drone_fault_relays/src/bin/gnss_fault_relay.rs`, `GNSS_FAULTS`)
playing the ten variants of the table. The gates are twice the 99th
percentile of three honest flights (r2626 to r2628): position residual
normalised 0.70, velocity 1.26, the fix against itself 2.0 m/s, the
position's step 0.16 m, the clock's step 0.072 s; the reaction time replayed
over the recorded readings by `gnss_trust_replay`: the trust lost on the
next reading, back 5.5 s after a fault ends. Measured over 1.6 km at 1.42 to
1.54 m/s: `hybrid` six of six at every goal within 0.3 to 1.5 m, the estimate
0.6 to 0.7 m from the truth at p50 and 3.5 m at most; `visual_inertial`
alone on the same route drifts 1.1 to 3.8 percent of the path (20 to 47 m),
8.6 m in height at worst, two flights of three ending in a contact (a canopy
under a hold on the drifting estimate, the ground under the vertical drift)
— the measurement item 40 repairs. Under the faults (stage 1.3, eleven
flights on e6b6d563, each fault 90 s in the middle of the route): lost, flap,
jam, degraded, walk, jump, replay, bad_time and the four faults of one flight
were each read on the next fix or within the half second the trust expires
in without a fix (0.0 to 0.6 s), the trust back 5.2 to 5.4 s after the fault
ended, the estimate 0.3 to 1.5 m from the truth at p50 inside the windows,
every goal within 0.2 to 1.6 m of the truth; bad_velocity was read on the
first fix and taken back 5 s before the end while the vehicle moved at
0.65 m/s, a lie under what the velocity gate reads, and lost again 0.2 s
later; return_offset (50 m) was rejected for 525 s and taken back once the
estimator's own drift allowance since the outage (33 m after 700 m without a
fix) could explain it, after which the vehicle followed the offset and missed
its last goal — the limit of one measurement without a second absolute
source (stage 4). One landing after a completed mission (jam) ended in a
flip and a rotor's contact with the terrain mesh (K30's descent at 0.5 m/s,
the autopilot's landing undetected for 2 s), one of nine hybrid landings on
the park. The cave's acceptance on the final code (Urban under the
imperfections profile): stereo set five counted, four at B within 0.43 to
1.65 m and one at 2.46 m (the register's row on the stereo B), 1.26 m/s mean,
no contact, the budget within K53 (the tick 22.9 / 30.9 ms); lidar set five
of five on a quiet host (r2681 to r2685: B 0.24 to 0.90 m, 2.44 m/s mean, no
contact, the tick's median 26.2 ms against K53's 26.4, its 95th percentile 34
and 37 ms on the two flights with nothing else on the host and 43 to 58 ms
with the owner's browser active) — the first lidar series, flown while a
second session and the desktop shared the host, lost one flight to a
feasibility loop on the upper floor 30 m short of B (r2676) and one to a
contact with the service room at 1 m of height (r2678), every CPU-side phase
of the planner's tick 20 to 40 percent longer in its tail and the medians
unchanged: the host's, read as foreign load (A4), the series replayed. R8
measured: the open-sky series flies at the cave's speed law (the pair's
braking contract, 2.1 m/s at 5.2 m of guaranteed range), 1.42 to 1.54 m/s
mean; the 10 m/s of R8 waits for stage 5's range. Found on the way and read
to their rules: the park's foliage rendered black by an emptied material
element (the pipeline repaired, 5d071431); K12 under daylight reads the lamp,
not the scene (`LIGHT_FAULTS=none` on the open sky); a route whose progress
credit never applied held r2629 42 m short of its goal for 1400 s (the retry
branch of the route execution selector named nothing; the tick names it
now, the repair waits for the first recurrence with the diagnostic); the
trust law read per fix missed an outage (the expiry without a fix, 262dadbb)
and a frozen clock (ca7d898d); a fused fix against the filter's own 0.06 m
moved it by a percent of the residual after an outage, so the estimator's
drift while unaided (4 percent of the path, the worst measured) lends the
trust's normalisation its allowance and inflates the whole window's
translation before the fix is fused (584d4341, 4c8ca7eb, e6b6d563). Stages
3 and 4 remain.

Stages 0 to 3 and 5 shipped in [v0.8.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.8.0) on 2026-11-20.

**Stage 5 flown again on 2026-11-20** (the flight code of c812a502; the goal of
2026-11-17, the acceptance before the release): the full set r3945 to r3949,
10.242, 10.169, 10.352, 10.275 and 10.306 m/s, 10.269 m/s mean, no contact,
every goal 0.65 to 1.41 m from the truth; the signal lost for 90 s r3950,
7.544 m/s, the first goal 5.46 m from the truth against 5.44 m allowed (the
register's row); the camera set alone r3951 to r3953, 1.699, 1.619 and 1.666
m/s, every goal within 1.63 m, no contact.

**Stage 5 done on 2026-11-13** (d5188337; the goal of 2026-11-05, part 4). R8 is
measured: five counted flights of the 1.6 km route on d5188337, r3451 to r3455, 10.313, 10.168, 10.151, 10.442 and 10.043 m/s, 10.223 m/s mean (143.9 to 149.6 s), no contact, every goal within its rule (0.58 to 1.48 m from the truth at the acknowledgement).
The stage was first flown whole on 337d262f on 2026-11-12 (r3399 and r3401 to r3404, 10.258 m/s mean); the cave's acceptance there left one lidar flight under a flight's floor (r3416, 1.762 m/s against 1.82: the clearance laws compared the body's clearance to the millimetre and held the vehicle at references it does not fly), and with that repaired (K18's contact clearance, bb539716) the whole stage was flown anew.
The set is the full one: the 3D lidar for the obstacles (35 m), the camera
set for the estimate, the satellite fix fused whole while it is trusted
(K56). What the stage built, each from a measurement of the flights before
it (specification K75 to K85, V3, A7): the open sky's speed profile from the
airframe's measured envelope (cruise and limit 15 m/s, 5 m/s^2); the leg over
everything the memory holds, found without a search (K76: its level, the
climb the time model flies soonest, the descent as long as the leg's speed
asks with an eased top and a foot a metre and a half over the goal); the
memory's line handed over after a reset of the autopilot's frame (K77, K81);
a descent brought to nought at its route's lowest height (K78); the goal's
capture where a vehicle past it rests when another leg follows (K79, K82);
the connector to a route's end (K83); the latest scan's cone of clear sight
as observed range (K85). The cruise is 13.5 to 14 m/s under the sensor's
braking contract (14.7 m/s at 35 m); of a flight's 146 s the climbs take 25,
the descents 23 and the three goals 12. A flight with the signal lost for
90 s flew 7.53 m/s (r3456: the trust withdrawn and returned by its rule, the first goal acknowledged some 29 s into the loss 9.99 m from the truth, beyond the 4.84 m F22 allows by the estimate's published uncertainty; on 337d262f r3405 flew 7.69 m/s with that goal 2.75 m off and within its rule: the register's row);
the camera set alone flies the route at the pair's contract, 1.69 to
1.74 m/s (r3457 to r3459; 1.59 to 1.65 on 337d262f). The cave's acceptance on the same commit:
the camera set r3441 to r3445 at 1.363, 1.332, 1.436, 1.451 and 1.349 m/s (1.386 mean against R3's 1.16), no contact, the goal 0.96 to 2.00 m from the truth, r3443's 2.00 m failing the capture radius's line (the register's row on the stereo set's acknowledgements);
the lidar set r3446 to r3450 at 2.248, 2.410, 2.397, 2.378 and 2.204 m/s (2.327 mean against R3's 2.28), the goal 0.13 to 0.53 m from the truth, no contact, no failing line and no route released as stalled.
What the stage leaves is in the register: the arrival's tails, the landing
beside a goal, the handover after a frame reset, the first leg's climb on
the spot and the tick's tail on the open sky.

## 41. Loop Closure: A Pose Graph Over The Flight's Keyframes

**Type:** localization, general; deferred, recorded on 2026-11-05 at the
project owner's word (the field's list of what an estimator is expected to
carry: SLAM with loop closure, pose graphs and non-linear optimisation).
Not proposed before a mission needs it; the measurement of stage 0 says when.

**Hard prerequisites:** items 13, 16 and 40 (the two estimators and the
registration against the vehicle's own map); item 34's survey mission and
the way home of item 19 for routes that return over seen ground; the replay
of the whole stack (K62) for stage 0. **Validation prerequisite:** item 39
for the kilometres where a drift grows.

**Validation environment:** any route that returns: the survey mission, B
and back, the open sky's 1.6 km flown as a loop; the real recordings of
item 25 for the references.

Both estimators are odometries: their error has no bound on a first pass
(the register's row). What holds it today is measured and partial: the
lidar-inertial estimate registers every scan against its own submap and
came to 0.1 to 0.2 m over 400 m, which is why item 13 deferred the closure;
the stereo estimate holds its heading by the magnetometer's prior (K60) and
its position by the registration along the way (item 40, which reads no
drift on a one-way route, K57), and drifts 1.1 to 3.8 percent of the path
without the satellite signal over the open sky (item 39). A loop closure is
the measurement that says "this place was seen before, from there", and a
pose graph is what spreads its correction over the flight.

The stages:

0. **The measurement.** Over recorded flights that return (the survey's
   flights, B and back, a loop on the open sky), replayed from their bags:
   the estimate's error at each return against the truth, per set and per
   length, with and without item 40's registration. The item goes on only
   where that error decides a mission (a goal missed, a memory doubled).
1. **The recognition.** A place seen again, recognised from what the
   vehicle keeps: the stereo keyframes' features, the lidar's local
   geometry. Deterministic, with a measured gate: a closure is one
   measurement with its residual, accepted while it agrees with the
   estimate's own uncertainty and dropped when it does not; nothing is
   remembered about a place beyond its keyframe, no latch.
2. **The graph.** The keyframes' poses optimised with the closures. The
   solver weighed against the onboard image and the arm64 build: a small
   one of our own over the few hundred keyframes of a flight, or GTSAM or
   Ceres as a dependency. The correction reaches the navigation as item
   40's does, a bounded turn and shift of the estimate's frame; the
   obstacle memory is one rigid grid, so what a correction does to cells
   written before it (left where they are, or the memory re-anchored) is
   the stage's hard decision, taken on stage 0's figures.
3. **The references.** ORB-SLAM3 and Kimera, which close loops, beside
   OpenVINS, which does not, over the real recordings of item 25 (EuRoC,
   NTU VIRAL): what a closure is worth on a real vehicle's data, and the
   bar ours is read against. For the lidar set a candidate reference is
   Kitware's LidarSlam ([related_work.md](related_work.md), read on
   2026-11-20): loop closure with TEASER++ and a pose graph with g2o, the
   closure not yet in its ROS 2 wrapper by its README; not built here.
   For the stereo set a candidate third reference that closes loops is
   visloc-rs ([related_work.md](related_work.md), read on 2026-11-22): a
   port of Basalt in Rust with a keyframe mapper, built without C++ or
   OpenCV; its own figures on EuRoC with the closure are 0.057 m (MH_03)
   and 0.072 m (MH_05), to be measured here before they are cited. Its
   recognition of a place without a network (VLAD with LSH over SIFT or
   ORB descriptors) is read for stage 1; not built here.
4. **Flown.** The survey and B and back on both sets, the open sky's loop
   on the stereo set without the signal.

**Stage 0 measured on 2026-11-09** (the goal of 2026-11-05, part 2; the survey flights of item 11, every one a route
that returns to its start, their bags recorded; `tools/estimate_error.py` for the estimate the planner flew by,
`tools/replay_variant.sh` and `tools/replay_compare.py` with the true poses for the stereo estimate replayed without
its aids, `tools/survey_map_check.py` for what the error did to the memory).

| Route | Set | Runs | Length, m | Estimate's error, p95 / at the return, m | Home by the truth, m |
|---|---|---|---|---|---|
| Urban survey | lidar | r3146 to r3168, eleven flights | 591 to 1124 | 0.20 to 0.82 / 0.06 to 0.63 | 0.18 to 0.76 |
| Urban survey, the building whole | lidar | r3189 | 906 | 0.25 / 0.17 | 0.58 |
| Cave survey | lidar | r3179 | 1354 | 0.56 / 0.13 | 0.41 |
| Urban survey | stereo | r3169, r3191, r3192 | 565, 1173, 594 | 0.88, 0.50, 0.29 / 0.49, 0.19, 0.16 | 0.72, 1.01, 0.37 |
| Cave survey | stereo | r3193, r3194 | 304, 250 | 0.51, 0.30 / 0.05, 0.04 | 0.36, 0.24 |
| Urban survey, on 00d1e1c6 | lidar | r3230 to r3232 | 593 to 675 | 0.27 to 0.50 / 0.05 to 0.27 | 0.33 to 0.64 |
| Finals survey, on 00d1e1c6 | lidar | r3233, r3234 | 1383, 871 | 1.22, 1.00 / 1.16, 0.40 | 1.20, 0.60 |
| Cave survey, on 00d1e1c6 | lidar | r3235, r3236 | 2070, 1338 | 0.57, 0.33 / 0.40, 0.13 | 0.51, 0.85 |
| Urban survey, on 00d1e1c6 | stereo | r3226, r3227, r3229 | 704, 550, 1072 | 0.94, 0.42, 1.24 / 0.21, 0.34, 0.30 | 0.79, 0.51, 0.76 |
| Open sky, three goals, the second 12.5 m from the start | stereo, no satellite signal | r3211 | 1653 (about 850 at the return) | 5.03 / 6.97 | 2.82 at the return, 5.74 at the last goal |

The stereo estimate replayed from the bags, its own pose against the truth (p50 / p95 / at the return, m):

| Run | As flown | Without item 40's registration | Without the magnetometer's prior (K60) | Without both |
|---|---|---|---|---|
| r3169 (Urban, 565 m) | 0.58 / 0.92 / 0.50 | 0.56 / 0.82 / 0.57 | 0.47 / 0.82 / 0.31 | 0.48 / 0.88 / 0.51 |
| r3193 (cave, 304 m) | 0.20 / 0.50 / 0.05 | | | 0.10 / 0.37 / 0.05 |
| r3191 (Urban, 1173 m) | 0.17 / 0.50 / 0.17 (the flight) | | | 0.42 / 2.30 / 0.88 |

The registration acted on 22 scans of 544 on r3169 and on 89 of 998 on r3191, by about two centimetres each. The
open sky's returning route on the stereo set without the satellite signal is r3211 (the scenario's three goals, the
second 12.5 m from the start; `LOCALIZATION_PROFILE=visual_inertial`): the return was acknowledged 2.82 m from its
goal by the truth after about 850 m, the last goal 5.74 m off after 1653 m, the estimate 5.03 m off at p95 and
6.97 m at the end, its frame's scale 1.0027 and turn 0.33 degrees. The rows "on 00d1e1c6" are the surveys flown
again on 2026-11-10 after item 11's repairs.

The verdict by the rule of the part (the error decides a mission where home is acknowledged beyond the capture
radius of 2.0 m by the truth, or a wall seen twice lies in the memory as two layers more than 0.5 m apart):

- **The lidar set: deferred by the measurement on Urban, and the item goes on in the held-out worlds.** On Urban
  fifteen returning flights of 591 to 1124 m come home within 0.76 m by the truth, the estimate within 0.63 m, and
  their maps hold no displaced sheet, as item 13 measured. In the held-out worlds home is never acknowledged beyond
  the radius either (0.41 to 1.20 m over 871 to 2070 m), but the estimate runs 1.0 to 1.2 m off at p95 in the finals
  world's tunnels, and the maps hold surfaces laid away from the truth: four sheets on the finals map of r3234 (the
  largest of 411 cells 0.71 m off, the truth's own surface held beside a third of it) and one of 281 cells 0.79 m
  off in the cave map of r3236, the truth's surface held beside it over 0.6: a wall laid twice by the rule. The
  dead reckoning along a degenerate axis, which carried the estimate 99.5 m in a straight tunnel (r3176), is bounded
  since K70.
- **The stereo set: the item goes on.** Home is never acknowledged beyond the radius (five flights, 0.24 to 1.01 m).
  On the routes of 300 to 600 m neither aid is what holds the return (0.31 to 0.57 m on r3169 with either or both
  off, 0.05 m in the cave); on the route of 1173 m the estimate without them runs 2.30 m off at p95, beyond the
  radius on the way, and comes home 0.88 m off against the flight's 0.17 m: the registration and the prior are what
  keeps the long route. And the memory is doubled even with them: the stereo maps hold walls laid twice (`survey_map_check.py`'s
  displaced sheets): on r3169 a wall of 1200 cells lies a second time 0.75 m from the true one, which the map holds
  too, with five more sheets (13 percent of the map's occupied cells farther than 0.5 m from the truth, the frame's
  scale 1.029); on r3191 fourteen sheets (3.7 percent), one of 270 cells 0.56 to 1.06 m off its wall. A wall laid
  twice narrows a passage by its second layer and is what the K rule of the map counts against the stereo set
  (K67's alignment bound of 1.0 m at p95). The surveys on 00d1e1c6 hold the same: nine to eighteen sheets on the
  three Urban maps (the largest of 2137 cells 0.79 m off on r3226). And on the open sky without the satellite signal
  the return itself is lost: r3211 acknowledged it 2.82 m from the goal by the truth, beyond the radius. Stage 1
  (the recognition) is where the stereo set's work starts.

**Stages 1 to 4 for the stereo set, done on 2026-11-26**, shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) (the goal of 2026-11-20, part 5; specification K92;
[localization.md](localization.md), "Loop Closure", holds the gates, the replays and the references' table). The
recognition keeps a keyframe a metre (ORB features with the pair's depth) and reads a new one against the ten
nearest old ones by the estimate; a closure passes six gates (inliers, the points' own residual, eight inliers off
their common plane, the filter's roll and pitch, 1.5 m and five degrees of the estimate, the agreement of the
candidates). The graph is a small solver of our own over four degrees of freedom; a closure moves the position and
leaves the heading, and reaches the navigation as item 40's frame offset does; the memory is left as laid. The
references on EuRoC V1_01 to V1_03 (absolute trajectory error, m): ours 0.042 / 0.046 / 0.128 with the closures
(0.050 / 0.046 / 0.129 without), ORB-SLAM3 0.039 / 0.019 / 0.025, Kimera-VIO's odometry 0.059 / 0.058 / 0.090;
NTU VIRAL gave no figure (every system diverged on our conversion). Flown on 2026-11-26:

| Flight | Length, m | Closures accepted / wrong | Estimate's error, p50 / p95 / at the return, m | Home by the truth, m | Displaced sheets |
|---|---|---|---|---|---|
| r4237, Urban survey | 903 | 132 / 0 | 0.43 / 0.64 / 0.06 | 0.04 | 9 (6.1 %) |
| r4238, Urban survey | 1120 | 41 / 0 | 0.30 / 0.58 / 0.03 | 0.83 | 9 (2.0 %) |
| r4239, Urban survey | 1100 | 7 / 0 | 1.06 / 2.13 / 0.38 | 0.47 | 16 (11.7 %) |
| the base without closures: r4233, r4234 | 1537, 593 | | 1.03 / 1.38 / 1.11 and 0.20 / 0.59 / 0.21 | 1.18, 0.44 | 19 (23.2 %), 13 (3.0 %) |
| r4240 to r4242, open sky without the satellite signal | 1576 to 1651 | 0 | p95 10.79, 4.88, 7.87 | the return 9.62, 3.22, 8.13 | |

No closure was accepted wrongly in flight (188 accepted over five flights with the acceptance's two) or on the
recordings. The return's error is bounded on the routes that return over seen ground (0.03 to 0.38 m against 0.21
and 1.11); the first pass is not (r4239: item 40's registration turned the frame a degree before the first
return, the closures read it and leave the heading). **Not met, and closed as a blocker of the goal:** over the open
sky's loop no keyframe had a candidate in four flights and the return stays 3.2 to 9.6 m off. The vehicle is again
within 5 m and 45 degrees of a pose it held over 13 percent of that route (the truth of r4235), but the estimate is
4.7 m off by then; with the candidates' radius and the innovation's bound widened to 4 percent of the path nothing
held (a trial of 2026-11-27 on the bag, not kept) 460 keyframes had candidates and none closed: the ground's
descriptors do not match (9 matches at the median). What holds a return there is not a closure by the forward
view (the register's row); the group flown once more after the trial (r4312, r4313, r4315) came back 3.59 and
5.67 m off, and r4315 lost the autopilot's position near its last goal and landed blind, without a contact; the acceptance on Urban stands (r4243 to r4252:
1.434 and 2.443 m/s; on the final code, after the survey's repairs of the day, r4270 to r4274 1.380 m/s and
r4282 to r4286 2.313 m/s, the lidar five flown twice: r4278 of the first stood at the start for its whole
flight under the host's load, the register's row). B and back was not flown (the goal forbade it). On
2026-11-27 item 40's registration got its target heading bounded to what the magnetometer holds (K57) and three more
surveys were flown: 33 closures and none wrong, home 0.25 to 0.81 m from the truth, 8, 9 and 13 displaced sheets
(r4299 to r4301), the acceptance after them 1.374 and 2.380 m/s (r4302 to r4311). What remains open for the stereo
set is in the register: the memory is left as laid, so the first pass's sheets stay; the open sky's ground is not
recognised (since 2026-11-28 a goal there without the satellite signal is judged by the estimate's published
drift, R2 and K95, and a camera looking down was probed and not built: item 39). A survey's replay repeats its flight since the same day (K62: the image source holds its frames until
the recorder listens, the camera's gain is recorded; r4317 and r4319 replay to 0.000 m at the 95th percentile). Replayed
with the closures off those two surveys stand 0.94 and 0.95 m from the truth at the 95th percentile and 0.15 and
0.32 m at the return, against 0.79 and 0.32 m, and 0.03 m, as flown (23 and 102 closures, none wrong; 5 and 14
displaced sheets). The acceptance on that code (901acc9d, 2026-11-28): the cameras 1.389 m/s (r4320 to r4324, one
goal acknowledged 2.34 m from it in truth, r4323: the estimate's heading 1.4 degrees off on a route without a
return, the register's row) and, flown once more, 1.384 m/s with none (r4330 to r4334); the lidar 2.243 m/s (r4325
to r4329); no contact. What lays the sheets was measured on the flights' records the same day (`tools/survey_sheets.py`):
3 to 9 sheets a map are laid by no estimate (the depth's own, one over the start in every map), the rest on the first
pass before any return, and an ideal re-anchoring of the memory by the closures would leave 8, 9, 12, 5 and 12 of
the 8, 9, 13, 5 and 14 (K92: the memory stays as laid, on the numbers). The depth's sheets were traced to the
matcher's two searches and removed the same day (K94, 897b2169: the far search answered for surfaces nearer than its
reach, the near one for far surfaces): on the frames and poses of r4319 and r4317 the maps hold 4 and 2 sheets
against 14 and 5 (`tools/replay_memory.sh`), and three surveys flown on the rule hold 7, 8 and 12 (r4335 to r4337:
92 closures and none wrong, home 0.24 to 0.43 m from the truth, no contact) against 19 and 13 before the closures,
none of them the sheet over the start; the acceptance after them 1.403 and 2.295 m/s (r4338 to r4347), no check
failed, no contact.

**The lidar set: whether a closure is needed, measured on 2026-11-26** (surveys on the lidar set with the stack's
bag; `tools/estimate_error.py --segments=250`, `tools/survey_map.py` and `tools/survey_map_check.py`,
`tools/ideal_closure.py --turn`, `tools/lio/degenerate_lines.py`, `tools/lio/false_recognition.cpp`):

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

Two more flights of the day are not in the table: r4256 (cave, 2382 m) is void, the simulated autopilot having
lost its IMU stream (specification A15), and r4261 (finals) met a wall through the first version of the survey's
recall (K59). What a registration by geometry would take for a place it is not:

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
Not implemented in this goal: the check ends with the verdict.

The navigation invariants hold: a closure is a measurement, never a rule
about a place; a wrong closure is a crash and is counted as one.

**The lidar set: stages 1, 2 and 4, done on 2026-12-08** (the goal of 2026-12-07, part 3; specification K107,
`ded5eae1`, `689a9c7b` and `42f654ba`; [localization.md](localization.md), "The Lidar Set's Loop Closure (K107)").
Shipped in [v0.10.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.10.0) on 2026-12-19. Way (1) of the verdict above: the revisit proposed by the estimate (the old
keyframes within the drift's bound, grown by the time the estimator carried an axis on the IMU), registered scan to
submap by the estimator's own registration, gated on figures read from seven records before any code
(`tools/lio/closure_gates.cpp`: no false recognition among 14 000 stress pairs, 147 of 155 loops closed), the
agreement of two old keyframes, into the stereo set's pose graph with the heading; the published frame follows the
graph at bounded rates, the memory stays as laid. Proven on the records by the estimator's replay, the 95th
percentile without and with the closure: r4253 1.70 and 0.40 m, r4258 0.95 and 0.16, r4267 1.01 and 0.53, r4268
1.20 and 0.52, r3916 1.67 and 1.15, r4254 6.46 and 6.20 (a slip of 6 m along a tunnel's axis, closed at the first
return 296 s later); none false. Flown, four surveys on the lidar with the closure acting (`1ef907a7`):

| Flight | World | Path, m | Closures (false) | Estimate's error p50 / p95 / end, m | Home by the truth, m | Vantages, the farthest by the truth, m | Displaced sheets (share) |
|---|---|---|---|---|---|---|---|
| r5003 | finals | 1476 | 132 (0) | 0.07 / 0.56 / 0.07 | 0.37 | 43, 1.41 | 1 (0.6 %) |
| r5004 | finals | 2088 | 185 (0) | 0.21 / 3.44 / 0.01 | 0.15 | 41, 0.92 | 0 (0.2 %) |
| r5005 | cave | 3014 | 98 (0) | 0.42 / 0.52 / 0.56 | the survey did not end in 3600 s | 27, 0.81 | 1 (0.5 %) |
| r5006 | cave | 1629 | 119 (0) | 0.09 / 0.53 / 0.02 | 0.30 | 48, 1.74 | 1 (0.6 %) |

Against the surveys of 2026-11-26: 1 to 11 displaced sheets a map at 3 to 25 percent, 2.8 and 5.9 m at the 95th
percentile on two finals flights and 43 vantages acknowledged beyond 2.0 m. r5004's 3.44 m is the estimator's own
slip, to 9 m along a tunnel's axis between 745 and 905 s, closed at the return; a closure corrects at a return and
not before (the register). Accepted with part 3's flights on `72fc1204` (2026-12-08 and 09): the cave on the lidar three goals of three
(1.40, 0.31 and 0.21 m from the truth; the base four of five, one at 2.01 m), the finals world's tunnels two of
three (0.70 and 1.12 m; r5011 spent 54 percent of its 900 s in the lower tunnel and ended 91 m from its goal, the
register's row on the maze of two levels), Urban five and five without a failed check (the stereo set 1.401 m/s,
the lidar 2.274; v0.9.0's 1.335 and 2.448), no contact; 89 closures in those flights, none wrong by the truth. Stage 3 (the references) is not done for the lidar set, and B and
back is not flown.

Flown again on 2026-12-10 after two repairs the surveys asked for (`55b58954`). r5004's slip was first bounded by
time (a carried axis counted unhealthy after 20 s): its flights met a tile on a ladder's descent (r5108) and the
bound was withdrawn the same day. The surveys on the code without it then met a surface twice: r5112 ran 80 m ahead
of its estimate down the sloped tunnel (the autopilot's level, which rests on the estimate's own velocity, held the
estimate at a stand; specification K70 since: no outside level on a carried axis, the barometer's height on one that
climbs), and r5111 followed its route down onto a tunnel's floor (lattice nodes placed along the vertical stood the
body 0.02 m over the floor; specification K112 since). With both:

| Flight | World | Path, m | Closures (false) | Estimate's error p50 / p95 / end, m | Home by the truth, m | Vantages, the farthest by the truth, m |
|---|---|---|---|---|---|---|
| r5114 | finals | 1081 | 85 (0) | 0.20 / 0.29 / 0.02 | 0.51 | 52, 0.97 |
| r5115 | finals | 1111 | 58 (0) | 0.28 / 0.46 / 0.04 | 0.10 | 42, 1.34 |
| r5116 | finals | 1226 | 102 (0) | 0.24 / 0.54 / 0.04 | 0.14 | 19, 0.86 |
| r5117 | cave | 2080 | 187 (0) | 0.23 / 0.49 / 0.02 | 0.25 | 70, 0.98 |
| r5118 | cave | 2797 | 345 (0) | 0.04 / 0.11 / 0.03 | 0.38 | 55, 0.81 |

Every survey ended and came home at its first attempt, with no contact and no failed check
(`tools/lio/survey_closures.py`; the vantages are the mission check's acknowledgements). r5116 is the one that
carried the sloped tunnel's axis, where r5004 slid (57 of its once-a-second lines with a degenerate axis, runs of
44 and 15 s; `tools/lio/degenerate_lines.py`): healthy throughout, 2.45 m off at the most by the truth, closed at
the return. The flights of the fix after them: the finals world's tunnels two
goals of three (r5119 and r5121, 1.33 and 0.90 m; r5120 spent 70 percent of its 900 s on the lower level and ended
70 m from its goal, the register's row on the maze of two levels), Urban five and five without a failed check (the
stereo set 1.369 m/s, r5122 to r5126; the lidar 2.339, r5128 to r5132), no contact.
The goal's other flights were not flown again (specification A14): the patrols and the inspections of item 47
(`393bde6c` to `6201a87a`) and the pairs of item 36 stand on their own commits, and since `6201a87a` the package's
flight code differs by these two rules alone, the estimator's on an axis it carries and the planner's on a node
placed along the vertical (`git diff 6201a87a 55b58954 -- drone_city_nav/src drone_city_nav/include
drone_city_nav/config drone_city_nav/launch`: five files).

Flown again on 2026-12-13 with the published frame sent where the obstacle memory has the place (specification
K116, `968b9a05`), the same four surveys:

| Flight | World | Path, m | Closures (false) | Estimate's error p50 / p95 / end, m | Home by the truth, m | Vantages, the farthest by the truth, m |
|---|---|---|---|---|---|---|
| r5191 | finals | 2368 | 155 (0) | 1.26 / 1.84 / 0.02 | 0.06 | 19, 0.81 |
| r5193 | finals | 1283 | 47 (0) | 0.08 / 0.23 / 0.00 | 0.35 | 31, 0.87 |
| r5194 | cave | 2033 | 233 (0) | 0.07 / 0.15 / 0.01 | 0.17 | 47, 1.01 |
| r5196 | cave | 1813 | 138 (0) | 0.18 / 0.28 / 0.02 | 0.54 | 44, 0.80 |

Every survey ended and came home with no contact and no failed check (three attempts beside them did not count by
the host: r5190 a freeze of 3.8 s, r5192 the simulator's factor, r5195 a pose 1052 ms old). r5191 is the first of
these surveys to go down to the finals world's lower level (49 percent of its flight under 20 m of height; r5114
to r5116 and r5193 stayed above), and it is over the bound of 1.5 m at the 95th percentile: on its way down the
sloped tunnel the scans did not observe the tunnel's axis for 20 s (42 lines with a degenerate axis,
`tools/lio/degenerate_lines.py`), the estimate slid 1.7 m along it, and nothing on the lower level was laid before
the slide for a closure to meet; no vantage was acknowledged there, and at the return the closures took the error
back to 0.11 m. Its record replayed reads 4.06 m at the 95th percentile and 3.00 m at the end without the closure
and 1.29 m and 0.02 m with it, the slide in both: a closure corrects at a return and not before, and the axis is
the register's row.

r5191's slide had a cause of this item's own making, found on its record on 2026-12-13: the rule of 2026-12-10
took the outside level away whole from a scan that follows a carried axis, the level turned about the tunnel's
axis and the accelerometer's bias learned the leak (specification K70). With the outside level kept about the
carried axis alone (`73927cce`) three finals surveys were flown (`73c2407b`), and one of them showed a second
cause, the planner's: a first route that ended at the edge of its goal's tolerance and was never searched again
(specification K117, `f64f8a36`). The surveys on both commits:

| Flight | World | Commit | Path, m | Closures (false) | Estimate's error p50 / p95 / end, m | Home by the truth, m | Vantages, the farthest by the truth, m |
|---|---|---|---|---|---|---|---|
| r5209 | finals | `73c2407b` | 1447 | 115 (0) | 0.22 / 0.43 / 0.01 | 0.34 | 21, 0.81 |
| r5210 | finals | `73c2407b` | 748 | 20 (0) | 0.14 / 0.51 / 0.16 | 0.35 | 35, 2.36 |
| r5211 | finals | `73c2407b` | 819 | 37 (0) | 0.10 / 0.74 / 0.06 | 0.17 | 8, 0.92 |
| r5212 | finals | `90e22064` | 1067 | 58 (0) | 0.10 / 0.41 / 0.01 | 0.20 | 19, 0.93 |
| r5213 | finals | `90e22064` | 2027 | 157 (0) | 0.23 / 0.57 / 0.11 | the survey did not end in 1800 s | 90, 1.28 |
| r5214 | finals | `90e22064` | 1108 | 69 (0) | 0.13 / 0.46 / 0.04 | 0.37 | 36, 0.98 |
| r5215 | cave | `90e22064` | 2526 | 310 (0) | 0.07 / 0.28 / 0.02 | 0.23 | 52, 1.08 |
| r5216 | cave | `90e22064` | 3020 | 357 (0) | 0.07 / 0.19 / 0.02 | 0.26 | 81, 0.98 |

No contact and no false closure in the eight (r5208 beside them did not count by the simulator's factor), every
flight at 0.74 m or under at the 95th percentile against r5191's 1.84. r5210's vantage acknowledged 2.36 m from
the truth is K117's finding; on `90e22064` the farthest of 278 acknowledgements is 1.28 m, and no capture
latched over 1.5 m from its goal by the estimate (`tools/route_ends.py`: one, two and none in the three flights
before; a first route ended over 1.5 m from its goal for 0 to 3 goals a flight against 1 to 6). r5213's survey
did not end in its 1800 s and so did not come home: it reached 70 goals where the others reached 6 to 30, at
their pace, three in four of its clusters outside the volume, which it covered whole (`tools/survey_choices.py`; the register's
row of the survey's ways and box). After the two repairs (specification A14): the finals world's goal on the
lidar reached in one flight of three (r5217: 0.71 m, 2.250 m/s; r5218 and r5219 went down the shaft at (151,
243) and ended their 900 s 45 and 75 m from the goal, the register's row of the maze of two levels), and in
r5219 the estimate slid 1.58 m along the corridor of y 218 in 8.3 s of weak information, at the rate of the
flights before it (`tools/lio/weak_axis_slides.py`; the register's row of the axis the scans do not observe);
Urban five and five without a failed check (r5220 to r5229: the stereo set 1.380 m/s, the lidar 2.307, every
goal within 1.83 m and 0.81 m by the truth), no contact. The cave's goal on the lidar, flown on the same flight
code (`b8a77de7`, 2026-12-14, r5230 to r5232): three flights of three without a failed check and without a
contact, the goal acknowledged 0.41, 0.92 and 0.87 m from the truth, 1.923, 1.863 and 1.866 m/s over 712, 1172
and 1116 m (on `72fc1204`: 1.40, 0.31 and 0.21 m, 1.857, 1.742 and 2.027 m/s over 872, 689 and 709 m), 0, 16 and
4 closures accepted and none false by the truth, the estimate 0.62, 0.93 and 0.34 m off at the 95th percentile
(`tools/lio/survey_closures.py`).

Flown again on 2026-12-17 and 18 on the goal's last flight code (`41f7823d`; the surveys' last two on `eaf437f4`,
whose one change since acts on the stereo set alone). The finals world's goal on the lidar was reached in two
flights of three (r5454: 0.79 m by the truth, 1.878 m/s; r5455: 0.41 m, 2.591 m/s; r5456 ended its 900 s on the
lower level, 1.9 m from the goal in the plane and 17 m under it, the register's row of the maze of two levels),
10, 6 and 18 closures accepted and none false, the estimate 0.70, 0.33 and 0.65 m off at the 95th percentile. The
cave's goal in three flights of three (r5474 to r5476: 0.69, 0.70 and 0.53 m; 1.820, 1.928 and 1.992 m/s; 0, 38
and 0 closures, none false; 0.84, 0.76 and 0.58 m at the 95th percentile). The surveys:

| Flight | World | Commit | Path, m | Closures (false) | Estimate's error p50 / p95 / end, m | Home by the truth, m | Vantages, the farthest by the truth, m |
|---|---|---|---|---|---|---|---|
| r5497 | finals | `41f7823d` | 834 | 40 (0) | 0.12 / 0.49 / 0.01 | 0.22 | 19, 0.86 |
| r5536 | finals | `eaf437f4` | 1302 | 118 (0) | 0.38 / 0.70 / 0.03 | 0.06 | 49, 0.93 |
| r5505 | cave | `41f7823d` | 1749 | 151 (0) | 0.28 / 0.93 / 0.01 | 0.04 | 56, 1.10 |
| r5537 | cave | `eaf437f4` | 2608 | 317 (0) | 0.13 / 0.38 / 0.02 | 0.28 | 67, 0.93 |

The paths are the truth's track. No contact and no false closure in the ten flights. Urban five and five without a failed check on both commits
(the ten counted of r5458 to r5468: the stereo set 1.382 m/s, the lidar 2.226; r5514 to r5523: 1.415 and 2.208), every goal within
1.10 m by the truth. The lidar's mean is under R3's 2.28 in both (the register's row of the lidar's speed).

**The lidar set: the axis its scans do not observe, 2026-12-20** (part 2 of the goal of 2026-12-18; the owner's
decision of 2026-12-18: three sources of motion along such an axis measured, the best built; specification K129;
[localization.md](localization.md)). Shipped in [v0.11.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.11.0) on 2026-12-25. In a level tunnel longer than the lidar's
range the scans do not say where the vehicle is along the axis, and the rotors' drag that carried it stood 0.16 to
0.26 m/s off at the median (r4254: 4.4 m of slide in 26 s). Three records were flown for the measure on the lidar
set with the camera block mounted, at a real-time factor of 0.35 (`tools/lio/record_axis_flight.sh`: the lidar,
the IMU, every frame of the stereo pair and of the camera that looks down, its rangefinder): r5623 the ordinary
flight, r5624 and r5625 a route of 48 goals through the corridor at y 218 and the bare tunnel at y 297; seven
degenerate stretches of 2 to 15 s. The three candidates, each on those stretches against the truth
(`tools/lio/axis_source_stretches.py`):

- the registration by the walls' relief with the map not laid from a carried place: unfit in four trial builds
  of the estimator over the thirteen records. The reading taken along the axis slides 1.6 to 3.8 m on five
  stretches; the map not laid from a carried place holds a tunnel at its exit, where the scans meet the map laid
  before it (r4254 0.76 m at the 95th percentile against 4.82), and loses 1.1 to 2.2 m where no earlier map stands
  at the far end; the two together lose the estimate (r4254 18 m, r5624 99 m). A bare tunnel reads 0.0004 of
  information a point: there is nothing to register;
- the camera that looks down with its rangefinder: unfit. Under the vehicle's light, which looks forward, its
  frame reads a mean of 4 to 6 of 255 and the floor's texture 0.33 under a pixel noise of 3; what it tracks is
  the edge of the light's own spot (a frame correlates 0.97 to 0.99 with the next one unshifted at 2 to 6 m/s,
  the reading is -0.07 of the true speed);
- the forward stereo pair, read by the stack's visual-inertial estimator: fit. A reading 0.99 to 1.00 of the
  stretches' time (175 to 194 features tracked), the velocity along the axis within 0.11 m/s at the median and
  0.13 to 0.41 at the 95th percentile, a place carried on it alone sliding 0.39 m at the most where the base
  slid 1.44 m.

Built (`e740b8a6`): on the lidar set with the block mounted the visual-inertial estimator runs beside the
lidar-inertial one, gives the autopilot nothing, and its velocity of the body is taken along a degenerate axis
in the drag's place (the series' set `axis`, `tools/world_series.sh`). Replayed with it, every degenerate scan of
the three records took the reading and the slide along the axis is 0.23 m at the most over the seven stretches
(the 95th percentile without the closure / with it: r5623 1.00 / 0.99 m, r5624 0.92 / 0.74 against the base's 2.29
/ 0.88, r5625 1.67 / 1.61 against 1.65 / 1.45); without a source the thirteen records replay to the byte, and the
estimator's scan time is the base's to a percent. Flown on `5e738f59`, every flight at its first attempt, no
contact, no false closure, the stereo estimator healthy throughout:

| Flight | Mission | Path, m | Closures (false) | Estimate's error p50 / p95 / end, m | Goal or home by the truth, m | Scans that took the source | Slides on the weak stretches, m |
|---|---|---|---|---|---|---|---|
| r5626 | to the goal | 625 | 4 (0) | 0.23 / 0.42 / 0.36 | 0.61 | 22 | 0.14, 0.16, 0.15 |
| r5627 | to the goal | 698 | 0 (0) | 0.56 / 1.40 / 1.52 | 1.40 | 30 | 0.31, 0.15 |
| r5628 | to the goal | 477 | 0 (0) | 0.35 / 0.62 / 0.62 | 0.94 | 26 | 0.31, 0.16, 0.17 |
| r5629 | survey | 1792 | 116 (0) | 0.37 / 0.78 / 0.11 | 0.57, landed | 240 | 0.04, 0.71, 0.45 |
| r5630 | survey | 691 | 17 (0) | 0.32 / 0.92 / 0.20 | 0.43, landed | 226 | 0.48 |

The three goals were acknowledged within the radius and no weak stretch slid over 0.71 m (0.09 to 1.58 m in the
flights before); both surveys ended with no frontier left, their eleven vantages acknowledged 0.26 to 0.86 m from
the truth. Urban five and five on `5e738f59` (r5633 to r5644, ten counted: the host went down under
the first chain, which had one flight, and two attempts were stopped under another task's load and flown again):
ten goals, no contact, no check failed, every goal within 1.35 m by the truth, the stereo set 1.441 m/s (1.381 to
1.509), the lidar 2.263 (2.005 to 2.340), `tools/flight_sweep.py` 0 of 10 with a problem; GitHub's run of the
commit green in both jobs.

Not met, one figure of the goal's own step: the record r5625 replays 1.61 m at the 95th percentile with the
closure where the step asked 1.0 m on the new records. It read 1.45 m before the source: the error grows where
every axis is observed (0.1 to 0.85 m over the climb to the upper level, no degenerate scan in it), as r5627's
flight shows it too, and is not the unobserved axis's. r4254's record carries no camera and replays 4.82 m as it
did: the blocker the goal of 2026-12-07 named for it stands for the record, and the same tunnel flown with the
source slid 0.01 to 0.19 m in the replays and 0.04 to 0.71 m in the flights.

The price: the stereo process as it stands computes its depth too, 3.1 cores of a simulated second at the median
on the lidar set where the estimator's own tracker and filter take 0.48 (the register); the pair and the
vehicle's light on the lidar set; a real-time factor of 0.35 in the finals world on the development host. A
vehicle that carries the lidar set alone rides the drag as before.

**The lidar set's heading, 2026-12-23** (step ж of part 2 of the goal of 2026-12-18; the owner's permission of
2026-12-22 for a mechanism that holds the heading; specification K133; [localization.md](localization.md)).
Shipped in [v0.11.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.11.0) on 2026-12-25. The figure not met above is the heading's walk, not the axis: 0.5 to 0.9 degree
in ten to fifteen minutes, a metre and more of place a hundred metres on. Measured before a build: the keyframes'
step and the map's reach shift the walk and do not hold it (93 replays of the three records: 0.27 to 2.09 m, a
fifth of the draws over a metre at the best setting); the walls' own direction differs a degree from place to
place; the stereo estimator's heading stands 1 to 12 degrees off; the magnetometer's field, by the true attitude,
stands within 0.02 degree of its rest's direction. Built (`35993501`, its share `0f4240bb`): where the camera
block is mounted the registration takes the field's horizontal direction, against its direction at rest, as an
outside heading, at a five-hundredth of the points' own information about the turn. Three records flown anew
with the magnetometer in the bag (r5727 to r5729, the route of r5625) replay with the source and the closure:

| Record | Path, m | No field: place p95, m / heading p95, degree | The field at a five-hundredth: place p95 / heading p95 | At a fiftieth: place p95 | Largest slide over a degenerate stretch, m | Closures (false) | Tick p95 with the field / without, ms |
|---|---|---|---|---|---|---|---|
| r5727 | 760 | 0.31 / 0.17 | 0.67 / 0.25 | 0.89 | 0.30 | 2 (0) | 41.3 / 42.3 |
| r5728 | 760 | 1.15 / 0.69 | 0.71 / 0.43 | 1.03 | 0.23 | 2 (0) | 39.4 / 38.9 |
| r5729 | 784 | 0.62 / 0.45 | 0.57 / 0.41 | 1.25 | 0.27 | 2 (0) | 43.2 / 42.5 |

Over fifteen replays (the three records, the scan's points 3900 and 4100 of 4000, the keyframes' step 0.45 and
0.55 m of 0.50) the five-hundredth reads 0.27 to 0.94 m and none over a metre; no field 0.31 to 1.57 m, six
over; a thousandth two over, a two-hundredth one, a fiftieth two of three. The ten earlier records and r5623 to
r5625 carry no field and replay as before to the last digit (r5625 1.61 m). Why a strong share is the worse: the
estimator turns the field through its own attitude, the field dips 63 degrees, and an error of the level reads
twice as large in the heading; the level is 0.15 to 0.21 degree off at the median for the estimate and 0.14 to
0.18 for the autopilot's attitude, so the heading the field gives, smoothed over 50 s, is 0.3 to 0.5 degree off at
the 95th percentile with either and 0.06 to 0.08 with the true level (`tools/lio/field_level.py`). Flown on
`301713a3`, each flight at its first attempt, no contact, no false closure:

| Flight | Mission | Path, m | Closures (false) | Estimate's error p50 / p95 / end, m | Goal or home by the truth, m | Slides on the weak stretches, m |
|---|---|---|---|---|---|---|
| r5730 | to the goal | 1162 | 17 (0) | 0.38 / 0.99 / 0.03 | not reached: the lower level | 0.17 |
| r5731 | to the goal | 1070 | 15 (0) | 0.39 / 1.33 / 0.53 | 0.66 | 0.08, 0.10, 0.09, 0.21 |
| r5732 | to the goal | 433 | 0 (0) | 0.13 / 0.46 / 0.46 | 0.69 | 0.22, 0.04, 0.12 |
| r5733 | survey | 708 | 53 (0) | 0.06 / 0.12 / 0.02 | 0.19, landed | no weak line |
| r5734 | survey | 762 | 25 (0) | 0.07 / 0.26 / 0.03 | 0.22, landed | no weak line |

Both surveys ended with no frontier left, their eight vantages acknowledged 0.05 to 0.90 m from the truth, and
read 0.12 and 0.26 m at the 95th percentile where the two before read 0.78 and 0.92. r5730 took the northern ramp
at (151, 220) down to the lower level, stood 17 m under its goal, came up again and ran out of the scenario's
time 114 m from it: the planner's optimism in the unknown, the register's row of the two-level maze (r5731 took
the same ramp and came back in time). What stands (the register): a flight through the tunnels is still within a
metre of the truth or not by the draw (r5731 1.33 m over 1070 m; the three record flights at a fiftieth read
0.45, 0.81 and 1.29 m, the three before the prior 0.42, 1.40 and 0.62): the field's heading is as good as the
level it is turned by, and no level on board is better than 0.15 degree. The prior takes the tail off; it does
not hold every flight within a metre.

Not met on the record the step was written for. r5623 to r5625 carry no field; with one emulated from the truth as
the simulator makes it (`tools/lio/emulate_field.py`: the world's field through the true attitude with the sensor's
noise; r5727 emulated replays 0.60 m against 0.67 with its own field) r5623 reads 0.80 to 0.93 m over five draws
of the noise (0.99 without a field), r5624 0.52 (0.74), and r5625 1.07 to 1.98 m (1.61): 1.31 to 1.46 at a
two-hundredth, 1.51 to 1.70 at a fiftieth, 1.27 to 1.52 with the level's prior at a tenth beside a hundredth (which
reads the other five records 0.39 to 0.73 m and is not built: it is K45's share, every lidar flight's). In r5625
the heading stays within 0.45 degree at a fiftieth and the place stands 0.66 m off where the vehicle enters the
bare tunnel at y 297; over that stretch (`tools/lio/replay_axis_stretches.py`: 6.9 s, 69 degenerate scans, 39 m)
it slides 0.51 m along the axis (the source's residue, under the stretch's own measure of 1.0 m) and 0.44 m across
it, and stands 1.33 m off after it; over the draws the stretch slides 0.16 to 0.51 m along and 0.34 to 0.62 m
across, with 0.42 to 0.90 m carried to it. A filter on a walk of half a degree in 250 s and a reading 0.3 degree off over 40 s holds 0.29 degree
at the best: no share of the field brings that record under a metre, and the step's measure of 1.0 m at the 95th
percentile is not met on it. The owner's decision of 2026-12-23: the measure is read on the records that carry
the field, where it is met (0.57 to 0.71 m), and r5625 stands as it reads here (the register's options for what
is left of it). Urban five and five on `301713a3` is item 47's
(r5742 to r5751: no check failed, the stereo set 1.444 m/s, the lidar 2.334).

This item is complete when, on routes that return over seen ground, the
estimate's error at the return is bounded by the closure on both sensor
sets (the figure measured against stage 0's), no closure is accepted
wrongly over the acceptance series and the recordings, the references'
figures stand beside ours, and R3's mean speed is kept. Size L.

## 44. Before A Real Vehicle: The Layers Of Safety Round The Stack

**Type:** safety, general; additions to item 27 from the review of the
analogs ([related_work.md](related_work.md)) and the owner's discussions of
2026-11-09 to 2026-11-13.

- **An external PX4 mode** (px4-ros2-interface-lib): the stack as a mode the
  pilot switches on and off, known to PX4's failsafes.
  **Built on 2026-11-24, a flag** (`px4_external_mode`; specification K91; the
  code of `8eb1f2fe`, the pilot's way of `19531f4b`). Shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) on 2026-12-06. The mode registers ("Drone City Nav", nav state 23), the
  pilot flies it through PX4's Takeoff and switches it off with any mode of
  PX4's (r4211: Land, the stack released and silent). The Urban five and five
  through it (r4212 to r4222): no contact, the lidar 2.278 m/s with every goal
  within 0.58 m, the stereo set 1.355 with two goals acknowledged 2.2 m off by
  the estimate's drift: the default stays offboard until an A/B of the stereo
  set separates the cause (the register).
- **A staged failsafe**: hover, emergency landing, landing without an
  estimator, motors off; a safety area.
  **Done on 2026-11-24, but for the safety area** (`7e530521`; specification
  K90). Shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) on 2026-12-06. **The safety area built and flown on 2026-12-22**
  (`e731c6fa`; specification K131; below). One ladder of four rungs, each
  entered and left by measurement; flown a rung a flight on each set with a
  planner or an estimator hung (r4204 to r4209), no contact; before it a hung
  lidar estimator ended in a rotor on the staging area's base at 3.3 m/s
  (r4196). The safety area was not built with it: it needs a position the
  failsafe can trust, the autopilot's geofence's (docs/px4_parameters.md).
  **Decided by the owner on 2026-12-18.** First defined that day as "the
  autopilot's geofence on the position estimate with the supervisor's
  answer"; read in the autopilot's source the same day, its geofence is
  evaluated only on a valid global position of home
  (`src/modules/navigator/geofence.cpp`), which a flight without the
  satellite signal does not have. Of the two ways, an origin given to the
  autopilot so that its own fence works, or the area checked by the flight
  supervisor, the owner took the second: the supervisor reads the
  autopilot's local position, holds an area given to it at launch, and
  declares a rung of the ladder when the vehicle is outside it; the
  autopilot is not touched, and its own geofence stays what a vehicle with a
  global position has (`drone_city_nav/config/px4/real_vehicle.params`).
  **Built and flown on 2026-12-22** (`e731c6fa`; specification K131;
  [flight_supervisor.md](flight_supervisor.md), "The Safety Area"; the goal
  of 2026-12-18, part 4). Shipped in [v0.11.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.11.0) on 2026-12-25. A scenario
  gives a box in the map's frame (`SAFETY_AREA_BOUNDS_M`); the supervisor
  reads the autopilot's local position against it, in the map's frame by the
  launch's own transform, and declares K90's rungs with K90's numbers:
  outside the box rung 1 at once, outside for 5.0 s rung 2, cause `area`,
  executed by the offboard. The vehicle is back when it stands 0.10 m
  inside the boundary (its estimate wandered 0.082 m at the most over 38
  stands of 27 flights). Flown: an ordinary Urban flight to the goal with a
  box that ends across the southern corridor before it, three flights a set
  (r5687 to r5692): rung 1 within 0.06 s of the planner's tick outside the
  box, rung 2 5.0 s after, the brake ended 2.8 to 3.3 m beyond the boundary
  on the lidar set (it leaves at 4.0 to 4.6 m/s, accelerating; the stack's
  stopping law gives 3.3 to 4.0 m) and no more than 0.65 m on the cameras,
  every vehicle landed on the corridor's floor and disarmed, no contact.
  Urban five and five with the box of the whole location (r5693 to r5702):
  no rung, no check failed, 1.430 and 2.346 m/s. What it is not: it reads
  the autopilot's estimate, so it answers a metre early or late where the
  estimate is a metre off (r5692: the truth stood 1.07 m inside), and it
  does not keep the vehicle in, the planner does. Of this item what is left
  open is the safety filter, the owner's to decide by its measurement.
- **A flight supervisor of its own process**: the safety of item 27's block 1
  (arming, the pilot's priority, the battery, the geofence, the lost link, the
  planner's heartbeat) independent of what it watches, speaking MAVLink to the
  autopilot itself, so that it outlives the planner and the middleware. The
  language (Rust was proposed; item 56) is the owner's choice.
  **The injections before it, measured on 2026-12-07** (`e169107f`, the
  flight code of v0.9.0 with the fault relays in Rust; Urban on the lidar, one
  flight a cell, a process killed or hung by the evaluation pilot at the 30th
  second of motion, `PILOT_EVENTS` `fault:kill:NODE@65` and
  `fault:stop:NODE@65`; read by `tools/injection_outcome.py`; the two cells
  of 2026-11-24 are the ladder's own flights):

  | Process | Killed | Hung |
  |---|---|---|
  | The planner | r4924: the launch goes down with it and the ladder with the launch; the autopilot's failsafe 1.2 s later, its landing where the vehicle stood (a ramp of 13 degrees), disarmed at +8.3 s | r4205: the stack's own rungs, the hold after 1.0 s and the landing from the sixth second, disarmed |
  | The offboard | r4923: the autopilot's failsafe 1.1 s later; 5.2 m flown at up to 2.7 m/s before its landing stopped the vehicle; on the floor at +4.6 s | r4922: the same failsafe; on the floor at +4.0 s, disarmed at +7.3 s |
  | The mission monitor | r4925: the launch goes down; the autopilot's landing, on the ramp at +6.3 s, disarmed | r4926: noticed by nobody; the vehicle flew to its goal and hung there armed until the run's window ended |
  | The obstacle memory | **r4928: a crash.** The planner warned and flew on over the field it had; a rotor on the staging area's base at 3.0 m/s 3.3 s later | **r4927: a crash**, the same way, 4.6 s later |
  | The estimator | r4929: the ladder's third rung, then the autopilot's own blind landing; on the floor at +6.5 s, disarmed | r4206: the same; left armed on the ground |
  | The uXRCE-DDS agent | r4931: the autopilot's blind landing; on the floor at +7.2 s, disarmed | r4930: the same, on the ramp at +6.9 s |

  The design that follows from it is [flight_supervisor.md](flight_supervisor.md);
  the interface a station commands it through,
  [supervisor_interface.md](supervisor_interface.md) (item 59, stage 0).
  **Built on 2026-12-07** (`785a926b`; specification K104, K90). Shipped in
  [v0.10.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.10.0) on 2026-12-19. The process `flight_supervisor`, in Rust, hears
  the planner, the offboard, the obstacle memory, the mission monitor and the
  position source, and declares the ladder's rung and its cause; the offboard
  executes the declared rung and reads the supervisor's own silence as the
  same rungs (1.0 and 5.0 s). It reads the autopilot over MAVLink on the
  onboard link, takes a station's commands there and passes them to the stack
  on the operator's channel; the returns on the battery and on a lost station
  are its decisions. It never arms and commands the autopilot no mode (K29).
  A planner or a monitor that crashes no longer takes the launch down.

  **The same matrix after it** (Urban on the lidar, one flight a cell, r4939
  to r4954 on `d90164f0`; the times of a rung are seconds of the process's
  silence):

  | Process | Killed | Hung |
  |---|---|---|
  | The planner | r4940: rung 1 at 1.0 s, rung 2 at 5.0 s; the stack's landing on the ramp at 0.52 m/s, stood, disarmed at +10.9 s | r4939: the same rungs; the ramp at 0.51 m/s, stood, disarmed at +14.7 s |
  | The offboard | r4943: the supervisor declares both rungs and nobody is left to execute them; the autopilot's failsafe 1.1 s later, 0.5 m flown, the floor at 0.69 m/s; as before | r4941: the same; the floor at 0.70 m/s, disarmed at +9.8 s; as before |
  | The mission monitor | r4945: rungs at 1.0 and 5.0 s; the ramp at 0.51 m/s, stood, disarmed at +14.0 s | **r4944: noticed.** Rungs at 1.0 and 5.0 s, braked from 3.5 m/s within 4.1 m; the ramp at 0.52 m/s, stood, disarmed at +12.3 s |
  | The obstacle memory | **r4947: a landing.** Rungs at 1.0 and 5.0 s, braked within 5.5 m; the ramp at 0.50 m/s, stood, disarmed at +13.5 s | **r4946: a landing**, the same way; the floor at 0.49 m/s, disarmed at +12.5 s |
  | The estimator | r4949: the third rung declared (0.5 and 3.5 s), the autopilot's blind landing; the ramp at 0.77 m/s, stood, disarmed at +10.7 s | r4948: the same; the ramp at 0.76 m/s, stood, disarmed at +10.3 s |
  | The uXRCE-DDS agent | r4951: the autopilot's blind landing; the floor at 0.70 m/s, disarmed; as before | r4950: the same, on the ramp at 0.37 m/s; as before |
  | The flight supervisor | r4953: the offboard's own rungs for its silence, 4.0 s apart; the floor at 0.51 m/s, disarmed at +12.2 s | r4954: the same; the ramp at 0.49 m/s, stood, disarmed at +14.8 s |

  No contact in any cell but a landing; the two crashes of the matrix before
  are landings, and the hung monitor is noticed. Beside the matrix, on
  `5fa22397`: a station heard and killed in flight is `home station_lost`
  10.0 s after its last heartbeat and a landing 0.23 m from the start
  (r4957; on the stereo set r4962, 0.09 m); the main battery drained is
  `home main_battery` and a landing 0.14 m from the start (r4959); a
  scripted operator's `stop`, `home` and new goal over the station's link
  are executed in one flight on each set (r4958: at rest 3.4 s after the
  stop at 3.2 m/s, the new goal acknowledged 0.53 m from the truth; r4963:
  0.39 m; flown again on `f24a04cb`, 2026-12-14, after the missions'
  commands entered the supervisor's link: r5233 at rest 3.8 s after the stop
  at 2.9 m/s, the goal 0.57 m from the truth, r5234 0.69 m, each landed and
  disarmed with no contact and no rung declared). The open sky with the
  signal lost, flown with the supervisor for the first time (r5239,
  `b37ff3ca`): the three goals inside "two sigma plus 2 m" (4.29 of 4.96,
  1.37 of 2.20 and 1.13 of 2.17 m), no failed check, no contact; at the
  signal's return the memory's new frame (K77) was 1.04 s of its silence
  and the first rung was declared for 0.15 s over a vehicle already
  stopped, the register's row of the memory's new frame. The matrix flown
  again whole on that code (`9ad90ae9`, r5240 to r5262, twenty-one cells
  and one of them twice): no contact but a landing in any; a planner, a
  monitor or a memory hung or killed is rung 1 at 1.01 to 1.05 s and
  rung 2 at 5.00 to 5.03 s of its silence and the stack's landing, an
  estimator rung 1 at 0.51 to 0.54 s and rung 3 at 3.51 to 3.54 s, a
  supervisor the executor's own rungs 3.90 to 4.00 s apart, each disarmed;
  the offboard's and the agent's cells end in the autopilot's own landing
  as before (cells that only a mode command to the autopilot would
  close); the station lost and the battery drained are `home`
  and a landing at home, the operator's commands executed on both sets
  (the goal 0.41 and 0.60 m from the truth). In r5250 the vehicle never
  left its start before the injection: the planner read the autopilot's
  alignment reset as a new frame over a late callback and the memory did
  not, and it waited for a lineage that never came; its cell was flown
  again (r5262), and the planner now takes the memory's verdict from
  its status (specification K77). On the stereo set the offboard killed and the supervisor killed
  end as on the lidar (r4960, r4961).
  Flown again whole on the goal's last flight code (2026-12-17 and 18: the
  lidar's seventeen cells on `41f7823d`, r5478 to r5494; the cameras' four
  on `eaf437f4`, r5538 to r5541), each at its first attempt: no vehicle
  collided in any of the twenty-one; rung 1 at 1.02 to 1.05 s and rung 2 at
  5.00 to 5.05 s of a planner's, a monitor's or a memory's silence, an
  estimator's or the agent's rung 1 at 0.54 to 0.55 s and rung 3 at 3.54 s;
  the offboard's and the agent's four cells end in the autopilot's own
  landing as before; the station lost, the battery drained and the
  operator's commands end landed and disarmed 0.39 to 0.51 m from their
  goals. Beside it Urban five and five declared no rung in twenty flights
  (the ten counted of r5458 to r5468, and r5514 to r5523), and the open sky with the signal lost
  at 30 s for 90 s acknowledged its goals 4.21 m (5.14 allowed under the
  fault), 1.06 and 0.96 m from the truth without a failed check (r5477).

  **What no process of the stack closes** (the offboard and the agent,
  killed or hung): the vehicle is the autopilot's, which lands it where it
  stands by its own parameters ([px4_parameters.md](px4_parameters.md)); the
  supervisor commands no mode for it, and the contact detector reads the
  undeclared landing as a collision. Recorded in the register, with the
  ways.

  **Found by the matrix and repaired.** The ladder's landing on the staging
  area's ramp went over (r4935: the thrust taken to its floor in the middle
  of the body's turn onto the slope): a landing's vehicle stands once its
  body has stopped turning as well (K105, `57457d8d`), and the stack's
  six landings on the ramp since stood. The supervisor's commands reached nobody
  (r4955: a volatile publisher against the operator's channel's
  subscriptions; `5fa22397`), and the heat events' two publishers were
  refused by the supervisor the same way (`3c938dfd`). In the first Urban
  acceptance the supervisor declared the mission monitor lost over a vehicle
  that had landed and disarmed (r4973: the monitor ends with its mission, and
  its process took 6 s to go, as it does in one flight of eleven); the
  monitor is no longer watched after the landing it reported (`0f81d7b7`).

  **Accepted on 2026-12-08** (Urban five and five on `2380f1c9`, r4986 to
  r4995, each counted at its first attempt): the cameras 1.413, 1.376, 1.429,
  1.286 and 1.464 m/s (mean 1.394; v0.9.0's 1.335), the goals acknowledged
  0.46 to 1.12 m from the truth; the lidar 2.470, 2.334, 2.207, 2.165 and 2.128
  (mean 2.261; v0.9.0's 2.448), 0.11 to 0.54 m. No contact, no failing check,
  no rung declared by the supervisor in any of the ten (r4993's monitor took
  3.4 s to go after its landing, unheard), and the sweep of the ten
  (`tools/flight_sweep.py`) shows no problem. Two acceptances before it were
  cut by what they found: r4973 (the monitor above) and r4984, a lidar vehicle
  that sank from its takeoff onto the pad: the simulated autopilot started on
  the airframe's hover thrust, 0.60 against the vehicle's 0.78, and its change
  to its own estimate in the plan's first second left its integrator charged
  downwards (specification K106, `c51ad177`; the five deepest dips after a
  takeoff in the week carried the same charge).
- **A manager of estimators** switching by health (VIO, LIO, GNSS), on item
  39's hybrid. **Closed by its measurement** (the owner's decision of 2026-12-18: a switch pays nowhere).
  **Measured on 2026-12-08, not built** (specification K108; the goal of 2026-12-07, part 3): on the
  one record that carries both sensors (r4867, the full set over the open sky with the signal lost for 90 s), the
  lidar estimator replayed beside the flight's stereo one is never the better by the metre and the half the rule
  asks: before the loss by 0.89 m at the median (the signal holds the estimate there), alike through the brake,
  and 4 to 102 m off over the open ground without the signal, where the stereo estimate holds 1.3 to 2.8 m. No
  record of a tunnel with both exists, and the launch runs the two estimators never together.
- **A safety filter** after the MPPI horizon that corrects a command by the
  distance field (a CBF), beside the supervisor that accepts or refuses.
  **The owner's rule of 2026-12-18**: it is built only if a measurement over
  the kept flights, made offline, shows what it would have corrected;
  otherwise this layer is closed by that measurement's record.
  **Measured on 2026-12-18** (`tools/safety_filter_need.py`, over the 904
  kept flights that carry a truth, 86 h in the air; the table in
  `log/tools/aos/safety_filter/`). The measurement gives the filter the best
  field it could have, the world's truth, and asks where the true vehicle
  could no longer stop short of the nearest surface by braking (the
  clearance less the latency's path and the braking distance of the closing
  speed, at 1.4 m/s^2 toward a surface over or under the body and the
  profile's 4 or 5 beside it). Of the 860 flights that count, 809 have no
  contact: the barrier is crossed in 509 of them, 2371 times, 646 s in
  72.8 h (0.25 percent of the time), each a motion that ended short of the
  surface, and each a braking the filter would have added. 51 have the
  simulator's contact line: 35 under the failsafe ladder or in a landing by
  dead reckoning, a descent onto what is under the vehicle, where such a
  filter has nothing to correct; 16 in flight (r1053, r1066, r1258, r1260,
  r1283, r1288, r1294, r1296, r1306, r1320, r2297, r3914, r3929, r5317,
  r5396, r5446), and in every one of them the barrier was negative before
  the contact, by 0.1 to 1.1 s (0.65 s at the median). So the measurement
  does not close the layer: before each contact in flight a filter that
  read the truth had something to correct.
  **Whether the memory held what was touched**, measured the same day at the
  owner's word (the same tool: the planner's own record of the last 1.5 s
  before each of the sixteen contacts, `mppi/mppi_track.jsonl`). Seven have
  no tick of the planner in that time (r1258, r1283, r1288, r1294, r1296:
  October's flights with the light's faults; r3914, r3929: the lidar
  estimate withdrawn, K70): the vehicle was being landed and not flown, and
  they are no contacts in flight. In the nine that do (r1053, r1066, r1260,
  r1306, r1320, r2297, r5317, r5396, r5446) the memory held a surface on the
  motion under execution within a metre of path in every one, the body's
  clearance to it 0.00 to 0.17 m at the vehicle itself, and the planner's
  state reads "no executable horizon" or "no executable route" among its
  ticks: the stack knew the surface and had no certified motion, and the
  vehicle went on. A filter of the memory's own field would have had the
  surface in nine of nine. By the owner's rule that is what the filter would
  have corrected: the layer is not closed by its measurement. Each of those
  contacts was repaired by its cause since (K70, K123, K125 and the rules
  before them); the filter would be a second net under them, at the price of
  the 2371 brakings of the flights without a contact and of every acceptance
  flown again. To build or not is the owner's.
- **The sensors' synchronisation** is no layer of this item since
  2026-12-18 (the owner's decision): it cannot be built without the sensors
  and kept the item open for as long as there are none. It stands in item
  27, block 4, with its text.
- **A law for a slow computer**: at a planner that ticks at 0.6 Hz instead of
  50 the vehicle flew on (item 36); too slow means slower or a hover.
  **Done on 2026-11-24**, shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) (the flight code of `94598d99`; specification K89,
  K24). A planned horizon carries a renewal promise measured over the
  planner's own last intervals (1.5 times the longest of 25, 0.2 s at
  least); the speed laws charge what it takes over its floor as reaction
  latency and admit no speed past 1.0 s; the offboard brakes a horizon
  held past its promise. What the load flights first showed was not a
  slow computer: at twice real time the autopilot's status was refused by
  the ratio of the clocks (r4181 touched the pad, r4182 a wall), and a
  horizon that lapsed unflown was held at its end, a metre under the
  vehicle. With both repaired the stack flies at 2.0 (r4183, 1.930 m/s),
  and the law's ladder is four load flights without contact:

  | Flight | Factor | The next horizon came after, p50 / p95 / p99 | Promise p50 / p95 | Ticks charged | At rest | Held past the promise / braked | Mean | Under 0.10 m of the truth |
  |---|---|---|---|---|---|---|---|---|
  | r4183, before the law | 2.0 | 56 / 89 / 138 ms | none | none | none | 18 intervals over 0.2 s, no brake | 1.930 m/s | 1.6 s |
  | r4184 | 2.0 | 55 / 93 / 147 ms | 200 / 264 ms | 7.8 % | 0 | 3 / 3 | 2.003 m/s | 4.0 s |
  | r4185 | 2.0 | 54 / 85 / 117 ms | 200 / 234 ms | 6.9 % | 0.62 % | 3 / 3 | 1.918 m/s | 0.0 s |
  | r4186 | 2.0 | 53 / 77 / 105 ms | 200 / 200 ms | 3.4 % | 0.94 % | 4 / 4 | 2.017 m/s | 5.6 s |
  | r4187 | 1.5 | 42 / 64 / 104 ms | 200 / 204 ms | 5.5 % | 0 | 2 / 2 | 2.283 m/s | 0.0 s |

  An ordinary flight is charged little: the lidar on Urban on 4.1 percent
  of its ticks in motion (r4188, 2.408 m/s, three horizons braked), the
  stereo set on 1.6 percent (r4189, 1.399 m/s, two), the open sky on 26.3
  percent (r4190, 10.364 m/s, two horizons braked at 12 to 14 m/s). The
  regression bag played at twice its rate shows the same law on a record
  (`tools/replay_stack.sh log/tools/replay/regression/r2918 2.0`): the
  promise over its floor on 8.7 percent of the ticks in motion against 0.9
  at the bag's own rate, at rest on 2.9 percent, the offboard's brake 22
  times against 10. The floor of 0.2 s against the laws' 0.10 s is the
  register's row.

## 46. Continuous Integration

**Type:** engineering, an independent recurring workstream.

GitHub Actions: the build, the unit and script tests, the replay gate on the
kept bags; the arm64 build on the free runners (item 27's block 2); then a
short flight of a minute or two (AirStack's way). The acceptance series stay
on the workstation.

**Reworded by the owner on 2026-12-18** (the agent's proposal of
2026-12-08). The replay gate's bags are the files of a release of their own,
each with its digest; the job fetches them, checks the digests and caches
them. The flight is no longer "on a GPU runner" (no free runner has a GPU,
and a runner of the owner's own would execute the code of others' pull
requests): it is a short flight on the CPU engine of the MPPI in a slowed
simulation on a free runner, if a measurement shows that the sensors render
there; if they do not, that part is closed by the record of the measurement,
with its figures.

**The bags' publication approved by the owner on 2026-12-18**: the replay
gate's two bags (7.1 GB: r2918 on the lidar 1.3 GB, r4868 on the stereo set
5.8 GB) go out as a release of their own, a storage and no release of the
code, in the manner of the `environment-assets-*` tags; a release's file is
2 GB at the most, so each bag is cut. Done on 2026-12-25 (below).

**The jobs written and checked locally on 2026-11-25**
(`.github/workflows/ci.yml`; [`testing.md`](testing.md), "Continuous
Integration"). Shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) on 2026-12-06. The x86-64 job: the dev
image, the format of the whole tree, the build, the unit tests but the two
that need a CUDA device, the script tests, clang-tidy and cppcheck on what a
push or a pull request changes. The arm64 job: the onboard image and the
package without the simulator, its unit tests, on GitHub's free arm64 runner.
Checked: `actionlint` clean; in a clean clone the steps by hand and the x86-64
job by `act`; the arm64 job's command under QEMU on the workstation. What the
clean clone and `act` found was repaired: the format and quality checks scoped
by what differs from HEAD checked nothing in a checkout (now the whole tree's
format, and tidy and cppcheck by the push's or the pull request's base); two
tests need a CUDA device; git refused a checkout another user owned and the
checks passed on nothing (now they fail); under emulation px4_ros2_cpp warned
of the package's options passed to it (now built apart) and the lidar
estimator test ran past ctest's 60 s (its timeout now 600 s, as the
visual-inertial test's). Run locally on 2026-11-25: the x86-64 job by `act` on
385a48b4, every step passed (the dev image in 17 min without the cache, which
`act` does not serve; the build; 165 unit tests and the two left out, the
gate's 167; 552 script tests), clang-tidy and cppcheck by `QUALITY_BASE`
checked by the step's command on three files; the arm64 job's command under
QEMU, the onboard image in 81 min, the package in 1 h 34 min on 16 emulated
threads without a compiler warning, and on 9b5253d6 161 of 163 unit tests: the two left
are those of 2026-10-26 (block 2 step 3 of item 27: the D* Lite repair's
states within a 20 ms budget, the first search within its budget), which
assume the workstation's speed; GitHub's arm64 runner is native.

**The first runs on GitHub (2026-11-25 to 28)** failed on two things the
local checks could not show, repaired on 2026-11-28: the arm64 job's
container had no home the runner's user could write, so the three unit tests
that start a ROS node failed in their fixtures (reproduced in the onboard
image as a user it does not know; `HOME=/tmp` as the x86-64 steps have it);
two script tests derived the flight's core masks on the CPUs of a 16-CPU host
and the runners have four (they skip there).

**The replay gate and a flight in CI, 2026-12-25** (the goal of 2026-12-18
on CI and the code's hygiene, part 1; `73c5d14d` to `1e30f034`;
[`testing.md`](testing.md), "Continuous Integration"). Not yet in a release (after v0.11.0).
The item is met in the owner's wording of 2026-12-18; it is a recurring
workstream and keeps its place.

- **The records are a release of their own.** The tag `replay-bags-v1`, a
  storage and not the latest release: r2918 (the lidar set) and r4868 (the
  stereo set), 7.46 GB in five parts of 1.9 GB at the most, each part's and
  each file's size and SHA-256 in `tools/replay_bags_manifest.json`
  (`tools/replay_bags.py` packs, fetches and checks). Fetched into an empty
  directory and compared with the kept records: identical; the gate's replay
  on the fetched copy passes. The stereo record carries frames of the Urban
  location, which item 57's stage 0 found free to redistribute (CC-BY-4.0;
  the release's text carries the attribution); neither record carries a host
  name, a user name or a path.
- **The replay without a GPU, measured first** on four CPUs of the
  workstation, the MPPI on its CPU engine (`tools/replay_without_gpu.sh`):
  the lidar record passes K62 at its own rate with the gate's own figures
  (0.016 m at p95); the stereo record diverges at 0.8, reads 0.059 m at 0.5
  and the gate's own 0.023 m at 0.35 and 0.25. The x86-64 job takes the
  records from the Actions cache (5.4 GB under zstd beside the dev image's
  3 GB of the repository's 10) or from the release, checks every digest and
  replays the lidar record at 1.0 (232 s) and the stereo record at 0.25
  (1372 s): the runner read the workstation's figures, 0.016 and 0.023 m,
  in both runs. A copy of the lidar record with 0.5 m/s^2 added to its
  accelerometer fails the step (0.465 m). The job takes 72 minutes with the
  replays.
- **Do the sensors render without a GPU: the lidar's do, the pair's do
  not.** On four CPUs, the simulator rendering in software (r5847 to r5852):
  the lidar's scans come at 10.0 of 10 a simulated second at factors of 0.5,
  0.2 and 0.1; the stereo pair's frames reach the estimator at 2.9, 5.2 and
  6.9 of 7.5 a second at the same factors. The planner on the CPU engine at
  the configuration's 8192 rollouts takes 3.3 to 4.8 s a tick and flies
  nothing; at 256 rollouts (the count r2482 flew on a CPU) a tick takes
  178 ms and a flight of 13 m to a goal by the start passes R1 and R2 in
  three minutes (r5853, r5856, r5857 at 0.5; r5860, r5861 at 0.2).
- **The flight in CI.** A job of its own on a push to main
  (`tools/flight_without_gpu.sh`): the autopilot cloned and built, the dev
  image from the x86-64 job's cache, the Urban location's assets fetched,
  the lidar set flown at 0.2 and judged by R1 and R2 alone; its records are
  the run's artifact. Two runs on two commits, one after the other
  (51846636507 on `43d6af2f`, 51855161536 on `1e30f034`): the flight passed
  in both, the true position 0.74 and 0.38 m from the goal, the step 221 and
  222 s, the job 44 and 41 minutes (bounded at twice that). It accepts
  nothing.
- **Found on the way and repaired** (specification K135, `fd0108c9`): the
  launch's waits were wall seconds at every factor. At 0.2 the stack met an
  autopilot 1.6 s of simulation old, the lidar estimate moved while the
  vehicle stood on its pad (four runs of four), and r5858 lifted off on the
  tilt it had spoiled and met the ground. The waits are simulation seconds
  in a slowed flight now. After it: the flight with no GPU at 0.2 twice,
  Urban five and five (r5867 to r5880: no failed line; 1.396 and 2.276 m/s)
  and the finals world on the lidar (r5862 to r5864: two goals of three,
  the third the maze's lower level; the register's row).

Not built, and why: a flight of the stereo set in CI (the pair does not
render at its rate in software); the plan's path in CI's replay (a few
hundred ticks on the CPU engine where the GPU's makes 5800 to 14 600), which
the workstation's gate replays. Not read: what makes the runner's checkout
differ from its commit to `git status` in the flight job (two lines of the
mission check outside R1 and R2).

**The runs read on 2026-12-18** (the owner's question whether CI flaps): of
95 runs since 2026-11-25, 83 ended in success, 9 were cancelled by the push
that followed them (one run a branch), 3 failed on 2026-11-25 to 27 (the
first runs, repaired on 2026-11-28) and one failed once and passed on its
second attempt: the arm64 job's image, `apt-get` 36 s into the job on
2026-12-08, a mirror and not the code. The arm64 job now builds its image
alone up to three times before the tests (`02237606`); the tests are never
repeated.

**Two things to keep in mind for this item** (read on 2026-12-18 in the ROS
Discourse threads the weekly news of 2026-12-07 named; nothing of them is
built).

- **A lidar without a GPU.** Gazebo Harmonic has a CPU lidar since gz-sim
  8.16.0 (the `CpuLidar` system, rays cast through the physics engine,
  brought back from Jetty; thread 60463, where its author measured a scan at
  7.0 to 7.4 Hz against 1.7 to 1.9 Hz of the GPU lidar rendered in software).
  It bears on the flight in CI on a runner without a GPU: the lidar set's
  sensor could be read there without a renderer. What stands in the way: the
  dev image carries gz-sim 8.13.0 and is not rebuilt (every flight's base
  stands on it), so a flight on the CPU lidar is a flight on another
  simulator's version and on another sensor model, and proves that the stack
  flies, not that the acceptance holds; the stereo set's cameras need a
  renderer whatever the lidar is. CI builds its dev image from the
  Dockerfile and so may already carry a newer gz-sim than the workstation's:
  to be read before such a job is written.
- **A bill of materials.** The EU's Cyber Resilience Act has the ROS
  project looking at SBOMs for its packages (thread 60731; the ROS PMC's
  minutes of 2026-08-25; SPDX in the OpenEmbedded working group's meta-ros).
  Nothing asks one of this repository today. If one is wanted, it is a job
  of this workflow: the two `Cargo.lock` files and the images' package
  lists are what it would be generated from, and Dependabot's alerts (on
  since 2026-12-18) read the same lock files.

**The flight's starts, 2027-01-02.** From 2026-12-31 the runners left the
simulated autopilot without its level on the pad (specification A18) in
five first flights of eight, where one of thirteen had been so before, and
two runs failed by it: one lost its second flight to the step's bound
after a void flight of 685 s, one was void twice. A void start is now read
at its first records and stopped there, and the job starts again, eight
starts at most (`tools/flight_without_gpu.sh`, the measure in
`scripts/autopilot_rest_level.py`): 134 s for a void start against 685.
Why the runners do it more often than before is not found: nothing in the
flight's code changed over those days. On the workstation the same four
CPUs gave three void starts of three and then two flights of two that
passed, the same hour, so the cause is the load at the start and not the
commit; a CPU reserved for the autopilot's process did not cure it (four
starts: 42.1, 4.8, 13.8 and 0.12 degrees) and was not kept. What would
cure it is the autopilot's level taken again once the vehicle stands, which
is the register's row on the estimator's outside level.

## 47. Mission Modules On One Core

**Type:** product, general (the owner's discussion of 2026-11-10; an answer
to R6's open question of the market: one core, several missions).

The core exists (localisation, the memory, the planner, safety, the return
home); "fly to a point" and "survey" exist. To add: a patrol (a route on a
schedule, repeated over its own map); the inspection of an object (a surface
flown at a set distance, covered by pictures, on the distance field); a
search of an area by heat; the following of a target the operator names (new
and large: an open-sky speed, a ground station; re-acquiring a lost target is
where a neural detector may be proposed, item 50); a relay (a vehicle that
holds the place from which the others keep their link to the station: named
in the discussion and not begun before the fleet, item 48, whose model of the
channel says where such a place is). Three parts shared by all:
a ground station and its command link (item 59), a dock (a landing on a marker,
charging, a takeoff on command), a fleet (item 48).

**The patrol and the inspection of an object, built and flown** (2026-12-09;
part 5 of the goal of 2026-12-07; specification F24, F25, R10, R11, K110;
[missions.md](missions.md)). Both are ordered in flight through item 59's
interface by its scripted station. Shipped in [v0.10.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.10.0) on 2026-12-19.

- **The patrol** (`393bde6c`) is the mission monitor's mode: the route's
  points as one goal at a time, lap after lap. Its first flights found a
  race in the planner's commit of a route for a standing vehicle (r5024 held
  1200 s at the goal with no route; r5025 stood 20 min on a blocked one),
  repaired and proven on the flights' bags (`81557f26`, `76d0992a`; K111).
  Urban, three laps between the scenario's start and its goal, four counted
  flights on `76d0992a`: r5026 on the lidar 1.724, 1.968 and 1.835 m/s and
  r5027 on the cameras 1.354, 1.290 and 1.458; from their maps r5028 2.444,
  2.419 and 2.282 and r5029 1.387, 1.419 and 1.407. No contact; every goal
  within 1.59 m by the truth; the estimate at a lap's end 0.02 to 0.10 m
  off; four landings. Not met: a later lap not under the first, in r5027
  (4.7 percent) and r5028 (1.0 and 6.6 percent), by the planner's wait for a
  first route and its no-route holds at surfaces (the register).
  Flown again on 2026-12-11 after a batch of repairs aimed at the wait: the
  stale prices of a re-placed lattice node (K113, `7a0b850f`) stay; the way
  back along the flown trail (K114, `c44898b5`, `766f8614`) removed the wait
  on the lidar (r5134: no route waited for more than 2.1 s, three laps in
  833 s against 1146 s), failed in flight in both its forms without a
  contact (r5133 stood 1200 s, r5135 went back and forth for 900 s) and is
  withdrawn (`0f5e3cc5`). The flights found a command lost when it came
  before the mission was ready (r5140; K31, `75b15536`). Counted: on
  `0f5e3cc5` r5136 on the lidar 1.817, 2.311 and 2.254 m/s, r5139 on the
  cameras 1.362, 1.260 and 1.442, and from r5139's map r5141 1.445, 1.438
  and 1.492; on `75b15536`, which differs by the command kept until
  readiness (a branch the three before did not take), from r5136's map
  r5143 2.062, 1.998 and 2.269, r5145 2.047, 2.096 and 2.164, r5146 2.195,
  2.286 and 1.614. No contact; every goal within 1.41 m by the truth; the
  estimate at a lap's end falling lap to lap; the first lap from a map over
  the first lap without one; six landings. Not met: a later lap not under
  the first, in r5139 (7.5 percent; a wait of 69.9 s for a route), r5143
  (3.1 percent; 36.9 s), r5146 (26.5 percent and under the lidar's floor;
  138.5 s) and r5141 (0.5 percent with no wait, the lap shorter in time and
  in path): the planner's wait for a first route in three, the routes' own
  difference in the fourth (the register). Two cameras flights were void
  and flown again, r5137 with a contact 2.7 s after the host's stall of
  2.56 s and r5138, by the stack's bag written to the flight's own
  filesystem (the register; `tools/host_pressure.py`). Urban five and five
  on `f648a6f1`: ten goals, no contact, the stereo set 1.341 m/s (r5147 to
  r5151), the lidar 2.255 (r5152 to r5156). The goal's other flights were
  not flown again (specification A14): since `55b58954` the flight code
  differs by K113 and the kept command alone.
  Flown a third time on 2026-12-12 after the repair of the wait itself: a
  vehicle without a route takes its first one where the planner's forward
  and backward searches meet (K115, `54ea880f`; on the flights' bags every
  objective's route within 4.0 s against 46.4 to 65.7 s). Eight counted
  flights on `ec3fc4bf`, laps 1, 2 and 3 in m/s: on the lidar r5157 2.150,
  2.193, 2.106 and from its map r5161 2.083, 2.368, 2.300, r5163 2.034,
  2.171, 2.200, r5164 2.281, 2.101, 2.393; on the cameras r5160 1.416,
  1.450, 1.433, r5165 1.427, 1.503, 1.508, r5168 1.400, 1.485, 1.359 and
  from r5160's map r5162 1.459, 1.490, 1.531. No contact; every goal within
  1.41 m by the truth; the estimate at a lap's end 0.03 to 0.34 m off; eight
  landings; the floors kept; no objective of a lap waited more than 8.7 s
  for its route (36.9 to 138.5 s before). Not met by the letter: three later
  laps of sixteen under their first, r5157's third by 2.0 percent, r5164's
  second by 7.9 and r5168's third by 2.9, each on the vehicle's stands
  where a route is revoked beside a surface (the register's no-route holds),
  none on a wait; and r5161's first lap from the map reads 3.1 percent
  under r5157's first without one by the mean speed while it closed the
  route 60 s sooner. Four cameras flights did not count by the host
  (r5158 the simulator's factor, r5159 and r5167 a pose 399 and 305 ms old,
  r5166 a freeze of 2.08 s); the three flown whole had both later laps over
  their first. The first objective of a flight from a map still waits 40 s
  on the lidar (the register). Urban five and five on `ec3fc4bf`: ten goals
  at the first attempt, no contact, the stereo set 1.372 m/s (r5169 to
  r5173), the lidar 2.396 (r5174 to r5178).
  Flown a fourth time on 2026-12-13 after the repair of the laying: on the
  lidar an accepted loop closure sends the published frame where the first
  keyframe near was laid (K116, `448a361e`; on the stereo set the same rule
  was flown twice, r5180 and r5182, doubled the error against the truth
  and was taken off, `32638770`), and the meeting of K115 is bounded
  (`5e5095ca`: r5179 on `448a361e` stood 208.9 s at its second lap's start
  on a descent with no deadline). Eight counted flights on `968b9a05`,
  each at its first attempt, laps 1, 2 and 3 in m/s: on the lidar r5181
  2.150, 2.150, 2.196 and from its map r5184 2.208, 2.273, 2.245, r5185
  2.204, 2.337, 2.234, r5186 2.180, 2.351, 2.182; on the cameras r5183
  1.445, 1.474, 1.505, r5188 1.409, 1.470, 1.544, r5189 1.387, 1.479, 1.483
  and from r5183's map r5187 1.441, 1.478, 1.495. No contact; every goal
  within 1.50 m by the truth; the estimate at a lap's end 0.02 to 0.54 m
  off and growing 0.05 m at most; eight landings; the floors kept; no
  objective of a lap waited more than 12.0 s for its route; sixteen later
  laps of sixteen not under their first. The first lap from a map: on the
  lidar 2.208 m/s and 310.7 s against 2.150 and 397.0 s; on the cameras
  474.5 s against 678.0 s and 1.441 against 1.445 m/s. The lidar surveys of
  item 41 flown after the change are in that item; Urban five and five on
  `968b9a05`: ten goals, no contact, the stereo set 1.428 m/s (r5197, r5199
  to r5202), the lidar 2.235 (r5203 to r5207).
  Flown a fifth time on 2026-12-17 and 18, after four repairs its own
  flights asked for. A flight from a map touched the start hall's floor
  3.6 s after its first route (r5396): the search's anchor, taken on the
  ground, had been kept through the take-off (K123). A flight stood 33.5 s
  at a patrol point with its route home certified, every horizon refused as
  planned from a stale input (r5444, K124; the repair's first form lost
  every such horizon and r5449 stood 435 s, found in its first flight and
  corrected). A rotor touched a shaft's wall under the offboard's brake
  after a bend from level flight into the climb was passed by 1.6 m (r5446,
  K125). Eight counted flights, laps 1, 2 and 3 in m/s: on the lidar
  (`41f7823d`, each at its first attempt) r5453 2.301, 2.323, 2.359 and
  from r5181's map r5450 2.186, 2.124, 2.491, r5451 2.226, 2.466, 2.321,
  r5452 2.051, 2.165, 2.266; on the cameras (`eaf437f4`) r5525 1.430,
  1.447, 1.491, r5534 1.420, 1.546, 1.458, r5535 1.313, 1.542, 1.508 and
  from r5183's map r5526 1.489, 1.474, 1.503. No contact; every goal within
  1.16 m by the truth; the estimate at a lap's end 0.02 to 0.26 m off and
  growing 0.07 m at most; eight landings; the floors kept; no objective of
  a lap waited more than 6.6 s for its route. Two later laps of sixteen
  read under their first: r5450's second by 2.8 percent and r5526's by
  1.0, each with one stand more in a shaft under the clearance laws (14.3 s
  against 7.6 s at (54, -6), 13.7 s against 5.1 s at (54, -24): the
  register's row of the holds at surfaces). The first lap from a map: on
  the cameras 429.0 s against 709.8, 1025.3 and 834.3 s without; on the
  lidar 309.5, 309.8 and 340.1 s against r5453's 330.1 s, r5452 ten seconds
  the slower with 10.5 s more of the same stands, and all three under
  r5453's first lap by the mean speed over a way 62 to 83 m shorter. The
  shafts' climbs are entered at 1.95 m/s in the plane at the most (2.2 to
  2.7 before K125). On the cameras the host carried another session's
  builds, and sixteen attempts of up to 45 minutes were stopped by the watchdog of
  the real-time factor, cut by the host's restart or annulled by the
  cargo-gc timer, and flown again.
  The part's own group is four flights, the second pair from the maps of
  the first: those maps were of 2026-12-13 above, so the pair was flown
  again from the maps of r5453 and r5525 (`tools/survey_map.py`, coverage
  0.892 and 0.847, each check passed). On the cameras r5543: 1.413, 1.500,
  1.512 m/s, the first lap 464.9 s against r5525's 709.8 s, every goal
  within 0.81 m. On the lidar r5542: 2.198, 2.149, 2.220 m/s, every goal
  within 0.59 m, no contact; its second lap reads 2.2 percent under the
  first with no stand of its own, and its first lap took 346.9 s against
  r5453's 330.1 s, its way home made longer twice by a route replaced on
  the way. So of the four flights of the group as the part defines it
  (r5453, r5525, r5542, r5543) three meet every condition and the lidar's
  flight from the map does not meet the two on the laps.
  The owner's measure of 2026-12-18 (specification R10) reads a later lap
  against its first within the laps' scatter of 3 percent and leaves out of
  a first lap an excursion through unseen space: by it the group of four
  meets the patrol's conditions (r5542's first lap 308.4 s without its
  excursion of 38.5 s, against 330.1 s).
- **The inspection** (`8a1347aa`, `af70df6a`, `000c4798`, `145ec791`) is the
  survey node's mode: the box grown by the distance surveyed, then
  viewpoints at the distance along the normals of the measured surface,
  planned again after each, a frame logged at each. Urban holds no
  free-standing object (by the truth grid the one volume of 3 to 30 m with
  nothing else within 3 m of it is the ring of the start hall's walls, a
  room), so it was flown on one face of the hall's north wall, 6 x 4 m
  between 10 and 14 m of height, at 1.5 m. The ladder: r5030
  covered 0.32 and r5031, after the plan was made again at every viewpoint,
  0.974. Counted: the lidar's r5032 and r5033 covered 0.961 and 0.990 of the
  truth's surface, the distance within 0.30 and 0.28 m of d at the 95th
  percentile and never under 0.97 and 0.83 m; the cameras' r5036 and r5037
  0.901 and 0.977, 0.43 and 0.41 m, 0.96 and 1.06 m (the cameras' first
  pair, r5034 and r5035, came home with no frame: the survey from the pad
  found nothing within the pair's reach, repaired by the entry to the
  volume). No contact, four landings. Flown again on the final flight code
  (`919d94da`, 2026-12-14, after the planner's repairs K112, K115 and K117
  and the hold of a command until the mission is ready), each at its first
  attempt: the lidar's r5235 and r5236 covered 0.966 and 0.984, the distance
  within 0.24 and 0.31 m of d at the 95th percentile and never under 0.93
  and 0.90 m; the cameras' r5237 and r5238 0.992 and 1.000, 0.25 and 0.48 m,
  never under 1.00 m; no contact, four landings (`tools/inspection_coverage.py`).
  In r5238 one approach point of forty-three goals was acknowledged 2.05 m
  from it by the truth: the route to it stalled 3.0 s with the vehicle at
  rest 1.86 m from the point and the vehicle was captured there, the
  register's row of a vehicle at rest at the rim of the capture radius.
  Flown again on 2026-12-16 to 18 after three repairs of the stereo set's
  flight: a vehicle held blind before the wall it had framed faced it on,
  and three seconds of that stand inside the radius captured the next goal
  from 1.0 to 1.9 m (r5371: two frames 2.3 and 2.4 m from the surface, the
  distance 0.60 m off at the 95th percentile; K122); the heading that turn
  names was then kept as an arrival's (r5510, r5511: three frames 86 to 173
  degrees from the surface; K126). Counted on the final code: the lidar's
  r5495 and r5496 (`41f7823d`) covered 1.000 and 0.982, the distance within
  0.34 and 0.36 m of d at the 95th percentile and never under 1.05 m; the
  cameras' r5512 and r5513 (`eaf437f4`) 0.938 and 0.997, 0.29 and 0.30 m,
  never under 1.11 m; no contact, four landings. Ten more flights between
  the repairs keep the same bounds (0.940 to 1.000; 0.19 to 0.34 m). In
  r5439 the memory had seen the wall's far face and the plan put viewpoints
  behind it: the vehicle flew round the city for 820 s to reach them and
  three viewpoints were given up at their 400 s (the register).

- **The inspection round a free-standing object, and the face in the command**
  (2026-12-20; part 1 of the goal of 2026-12-18; specification F26, F27,
  K128 and the changes of F25 and K110; [missions.md](missions.md)).
  Shipped in [v0.11.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.11.0) on 2026-12-25. The object is a box 3 x 4 x 3 m that a
  scenario sets down in the start hall at the launch (`SCENARIO_OBJECTS`,
  `scripts/scenario_objects.py`): Urban's file and its truth are not
  changed, the object's truth is a copy of the grid with the box in it, and
  its place is chosen by the truth (`tools/object_candidates.py`,
  `tools/truth_with_box.py`): the blocker the goal of 2026-12-07 named, no
  free-standing object in Urban, is lifted by it (r5607, r5608, r5610,
  r5611). The owner's two rules of 2026-12-18 are built:
  a face named in the command (a normal after the distance; by MAVLink a
  command of its own before the inspection, `MAV_CMD_USER_2`) is the only
  surface planned, and the way to a viewpoint is bounded by the object's
  size (the perimeter in plan of the box grown by the distance plus its
  height; from the first frame on, the path flown since the last frame plus
  the planner's route ahead), a viewpoint over it given up at once with the
  face it looks at. On the record of r5439 the bound cuts the far face's
  first viewpoint (38.72 m against 31.0 m).
  The ladder on the lidar (r5598 to r5602) found four things, each repaired
  and flown again. A viewpoint was held the distance off the floor as off a
  wall, so the vehicle stood 1.25 m over it and the lidar set's camera saw
  nothing of the object's lowest 0.9 m (r5598: the sides 0.762 by the
  truth): the distance is now held from what stands beside the viewpoint,
  the floor by the clearance law, and a viewpoint the floor refuses is
  raised while its surface point stays in the frame (K110, `19a4a21e`). The
  first place of the object stood 3.4 m from a ladder of the hall, inside
  the approaches' corridor (r5599: one face 0.684): the place's free shell
  is the distance, the approach's 2.5 m and the clearance law. The survey
  before the passes read frontiers outside its volume within the sensor's
  reach, 35 m on the lidar, and took the vehicle through the city and a
  level down (r5600: 25 frontiers in 56 s, then an entry of 145 m given up
  on its time; r5601: 134 m, given up, the hull 0.72 m from the truth 60 m
  from the object): an inspection's survey reads frontiers in the box grown
  by the distance alone (F25, `56398513`; r5602: three frontiers, 19 s, an
  entry of half a metre, 18.5 min of flight for 26). On the cameras the
  stereo memory laid a face it had seen only from its corners one to two
  voxels beyond the truth, outside an order grown by one voxel (r5603: that
  face with no viewpoint, the sides 0.760): the order is the object grown
  by 0.5 m, as the wall's was. And the rule that raises a viewpoint raised
  one over the object itself (r5603: the envelope's foot 0.12 m over the
  box's top by the truth, no contact; r5609): no viewpoint stands where a
  point of the measured surface lies within the clearance law of it in plan
  (K110, `f2e42aa3`).
  Counted, six flights, each at its first attempt, no contact, six landings
  with a disarm, no viewpoint given up for its way or its time. Round the
  object without a face, the four side faces together and the least of
  them by the truth, the frame's distance from d at the 95th percentile and
  the least horizontal distance to the truth over the passes: the lidar's
  r5607 0.971, 0.946, 0.38 m, 1.27 m and r5608 0.961, 0.910, 0.41 m, 1.12 m
  (`fcb6b21f`); the cameras' r5610 0.982, 0.955, 0.51 m, 1.01 m and r5611
  0.957, 0.883, 0.29 m, 1.44 m (`ba6128fc`). The hall's wall with its face
  named, no viewpoint on its far side: the lidar's r5605 1.000, 0.30 m,
  1.07 m in 645 s of flight (r5495 and r5496 had flown both sides) and the
  cameras' r5606 0.995, 0.21 m (`fcb6b21f`). Not met, by 0.01 m: r5610's
  distance at the 95th percentile, the stereo set's laid surface, rest and
  estimate together (the register; r5604 and r5609, flown before the last
  rule, read 0.54 and 0.43 m). The top of the box is not framed: both
  sets' cameras look level along the heading (0.01 to 0.09 of it covered;
  the measure reads the side faces, the top is told apart). Urban five and five
  on `ba6128fc` (r5612 to r5621): ten goals at the first attempt, no
  contact, no check failed, every goal within 1.20 m by the truth, the
  stereo set 1.360 m/s (1.330 to 1.395; 1.358 at v0.10.0), the lidar 2.288
  (2.039 to 2.547; 2.212), `tools/flight_sweep.py` 0 of 10 with a problem;
  GitHub's run of the commit green in both jobs.

- **The frame's distance by the scan, and the arrival at a stop** (2026-12-22
  and 23; part 1 of the goal of 2026-12-18 and the owner's choice of
  2026-12-22; specification K132 and K134; [missions.md](missions.md)).
  Shipped in [v0.11.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.11.0) on 2026-12-25. The one measure left open above, the
  frame's distance in r5610, was the vehicle at rest a quarter metre off
  its viewpoint and the memory's surface up to half a metre off the
  truth's together: the range to the object is now read on the last scan's
  own returns inside the order, and a vehicle that rested more than 0.25 m
  off the distance flies the viewpoint again, set where the range says the
  distance is (K132, `ed389500`; the range against the truth: +0.03 to
  +0.05 m at the median, 0.16 to 0.20 at the 95th percentile, r5703 and
  r5704). Flown on `35fdf4e1` (r5708 to r5712, r5714; Urban five and five
  r5715 to r5724, no check failed), the frames stood within 0.18 to 0.30 m
  of the distance at the 95th percentile in all six, and one leg came
  0.80 m from the object for a tenth of a second where the clearance law is
  0.82 (r5708, no contact): 0.68 m before the route's end the endpoint's
  law admitted 1.14 m/s and 0.2 m on nought, no horizon could be assembled
  and the one in hand flew on. Over 983 legs of thirteen flights the
  vehicle had passed its viewpoint by 0.31 m at the 95th percentile and
  0.75 m at the most (`tools/inspection_legs.py`), and in Urban it passed
  its goals at 0.6 to 1.1 m/s and rested 0.15 to 0.43 m past them. The
  owner chose the planner's arrival: a stop is approached no faster than
  the distance left over e times the lag the speed laws charge, 1.09 s
  (K134, `23eb5186`; a loop that follows with a lag passes a stop it is
  driven to any faster). Flown on `301713a3`, six inspections at the first
  attempt but one the host refused, no contact, six landings with a disarm,
  no viewpoint given up: round the object the sides together and the least
  of them, the frame's distance at the 95th percentile and the least
  distance over the passes read 0.967, 0.901, 0.20 m, 1.12 m (r5735) and
  0.967, 0.910, 0.21 m, 1.18 m (r5737) on the lidar, 0.992, 0.989, 0.31 m,
  1.02 m (r5738) and 0.975, 0.946, 0.31 m, 0.97 m (r5739) on the cameras;
  the wall with its face 1.000 and 0.22 m (r5740), 0.992 and 0.18 m
  (r5741), every frame from the hall's side. R11 is met whole in the six.
  The advance on the lidar is 0.17 m at the 95th percentile and 0.27 m at
  the most; on the stereo set the truth reads 0.26 to 0.40 m, the
  estimate's own error. What it costs and what stands (the register): the
  passes round the object are longer on the lidar (1329 and 1622 s against
  1185 and 1192), the vehicle resting short of a viewpoint and being
  brought in by the scan's rule 20 to 31 times a flight, and in Urban a
  goal is reached by a second approach where the route's own end stands a
  metre before it (r5725). Urban five and five on `301713a3` (r5742 to
  r5751): ten goals at the first attempt, no contact, no check failed, every
  goal within 1.49 m by the truth, the stereo set 1.444 m/s (1.384 to
  1.495), the lidar 2.334 (2.265 to 2.428), `tools/flight_sweep.py` 0 of 10
  with a problem; GitHub's run of the commit green in both jobs.

- **The time an inspection's frame takes** (2026-12-24; the goal of
  2026-12-23, stage 3; specification K110 and K132; [missions.md](missions.md)).
  Shipped in [v0.11.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.11.0) on 2026-12-25. Since the arrival's law a frame round
  the object took 16.6 and 17.6 s on the lidar against 15.7 before it, and
  the whole of the gain was viewpoints flown again for their distance, 12 s
  each, 20 to 31 a flight (`tools/inspection_repeats.py`). The law's own
  share was the smaller, 8 and 11 of them. Two repairs, both in the mission:
  a surface cell no plane reaches is held at its centre and not at its face
  on the open side, which stood a voxel in front of the true face in 28 of
  31 viewpoints flown again; and the range asks for the viewpoint again a
  quarter metre too near and 0.35 m too far, since it reads the surface as
  far as it is or farther and the vehicle rests as far short the second
  time as the first. The first alone changed nothing (r5752: 26 repeats,
  18.1 s a frame). Flown on `e5bb74f9`, each flight at its first attempt
  (r5753 to r5760): round the object 13.7 to 14.6 s a frame on the lidar in
  four flights (2 to 5 viewpoints flown again in 78 to 90 frames) and 14.1
  and 14.5 s on the cameras in two (4 and 6 in 49 and 47; 18.0 and 19.9 s
  before); the sides covered 0.961 to 0.984, the frames within 0.22 to 0.31
  m of d at the 95th percentile, the wall on each set as before, R11 met in
  all eight, no contact, the sweep without a finding. The vehicle comes
  nearer the object: 0.94 to 1.02 m at the least over the lidar's passes and
  0.88 m on the cameras once, the law's 0.82 m kept (the register's row of
  the arrival near a wall). A top-up from where the vehicle rests, the
  goal's first candidate, cannot be flown by the one planner: a goal within
  the capture radius is taken as reached.
- **The stands in a shaft's throat: what stands between the memory and the
  truth, and the clearance laws' reading** (2026-12-22; part 3 of the goal of
  2026-12-18; specification K130; [obstacle_mapping.md](obstacle_mapping.md)).
  Shipped in [v0.11.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.11.0) on 2026-12-25. In a shaft's throat the vehicle
  crawled with the true body 0.45 m off the walls, and the register read it
  as surfaces laid "up to two voxels" from the truth. Measured on 18 flights
  and seven kept bags, each replayed as it is and with the autopilot's pose
  replaced by the truth (`tools/memory_surface_gap.py`,
  `tools/true_pose_bag.py`): in the seconds a patrol crawls with a contact
  the true envelope stands 0.33 m (the lidar, 254 s) and 0.39 m (the stereo
  set, 110 s) over what the planner reads, and that is the distance field's
  conservative query (0.22 and 0.21 m: a sample of the body in the layer of
  voxels beside an occupied one reads nought, so the body is held one whole
  voxel off every occupied voxel), the voxel's own face before the surface
  it holds (0.13 and 0.10 m), the laying (the sensor: 0.06 and 0.12 m) and
  the estimate (-0.09 and -0.04 m: it stands off the truth alike at a laying
  and at a pass and costs nothing). The memory's laying is not the cause.
  Built (K130): the clearance laws of the motion under execution, of the
  route and of a vertical motion's column read the occupied voxels themselves
  where the field's bound reads under the tube of the speed a contact is left
  at (0.075 m, K18's 1 m/s), up to that tube. A band of one voxel was not
  taken: on the records it reads the body at 0.25 m with the true body 0.18 m
  off a wall, and admits 3 m/s there. On the bags replayed on the build the
  laws' reference stands under 0.5 m/s in 33 of 168 of the base's held
  seconds against 71 of 170 (the lidar) and in 27 against 39 of 71 (the
  stereo set); the planner's tick is within 3 percent.
  Flown on `c4351402` (2026-12-21 and 22), no contact in 25 counted flights.
  Three patrols on the lidar (r5645 to r5647) and the patrol's group of four
  (r5648, r5658, r5659, r5661; R10 met whole: the later laps +5.2 and +1.2,
  +0.6 and +7.7, +15.4 and +14.5, +0.7 and -0.7 percent from their first,
  the first lap from a map 313.6 s against 377.6 and 449.6 s against 1123.1,
  goals within 1.22 m): on the lidar without a map the vehicle rests under
  the two clearance laws 9.7 to 14.9 s a flight against 12.7 to 46.2 s in the
  four patrols before (12.2 against 25.7 at the mean), the laws' reference
  stands under 0.5 m/s in 6.4 to 8.4 percent of the ticks against 9.6 to
  14.9, the seconds the rollouts read a contact with the true body over
  0.25 m off are 20 to 32 against 25 to 51, and the laps' mean is 2.309 m/s
  against 2.262. The object's inspection on both sets (r5663, r5678: the
  sides 0.971 and 0.984, R11 met), the finals world's tunnels (r5665 to
  r5667, three goals of three) and the cave (r5668 to r5670, three of three)
  on the lidar, Urban five and five (r5671 to r5675 the lidar 2.315 m/s,
  2.171 to 2.471; r5679, r5681, r5684 to r5686 the stereo set 1.429, 1.365
  to 1.471; goals within 1.12 m, no check failed).
  What stands (the register): in the seconds that remain the true body still
  keeps 0.33 to 0.45 m at the median. The rollouts' population reads the
  field's bound on the device (a scan of the voxels in each of its 655
  thousand states a tick does not fit the tick), and where the laws
  themselves still read the body within 0.05 m it is K27's heights half a
  metre under and over the body that meet a throat's edge (27 of 37 seconds
  of the three patrols), with the true body 0.40 to 0.61 m clear.
  Read as the law reads a body (the owner's measure of 2026-12-22: the hold by the laws' own reading, the true clearance the least of K27's three heights; `tools/slow_clearance.py`): in the 14, 7 and 16 seconds of the three patrols and the 9 and 4 of the group's two lidar flights in which the laws held the body within 0.05 m the truth stands 0.07, 0.05, 0.13, 0.06 and 0.00 m off at the median, two seconds of the fifty over 0.25 m: where the laws hold the body a surface is there, at a height the estimate's error may put the body at.

**The part's acceptance** (2026-12-09, `6201a87a`: the flight code of
`145ec791`; Urban five and five, r5041 to r5051): ten counted of ten, no
contact, ten landings on the level floor, the vehicle resting level
(`tools/landing_patch.py`: the tilt 0.0 degrees, the touchdown 0.50 to 0.53
m/s; K109: no landing is moved). The stereo set 1.363 m/s (1.230
to 1.439; the floor 0.93; 1.401 in the series before it, r5014 to r5018, and
1.335 at v0.9.0), the lidar 2.304 m/s (2.054 to 2.446; the floor 1.82; 2.274
before, 2.448 at v0.9.0). One goal of the ten was acknowledged outside the
capture radius by the truth: r5041, the stereo set, 2.73 m, its estimate's
frame turned 2.03 degrees over a route that does not return (the register's
row on the stereo set's goal; the nine others 0.13 to 0.77 m). Four attempts
were stopped by the watchdog of the real-time factor and flown again (r5038
to r5040 and r5042): the host carried other work in those minutes. GitHub's
run of the series' commit is green in both jobs.

Flown again on 2026-12-10 on `858ce91e`, the goal's last flight code (since
`6201a87a` the launching scripts alone: the step controller's wait and the
container's namespaces of item 36, whose Urban series this is): r5096 to
r5105, ten counted of ten at the first attempt, no contact, no check failed,
every goal acknowledged within the radius by the truth (0.39 to 1.23 m), ten
landings on the level floor (the tilt 0.0 degrees, the touchdown 0.49 to 0.55
m/s), the stereo set 1.400 m/s (1.342 to 1.451), the lidar 2.247 (2.137 to
2.291), `tools/flight_sweep.py` 0 of 10 with a problem; GitHub's run of the
commit green in both jobs. Nothing of the stereo estimate changed between the
two series: the register's row on its goal stands as it was.

The item stays open: the search by heat, the following of a target, the
relay and the dock are not begun (the dock is a proposed stage below).

**Before the inspection is taken further** (the owner's word of 2026-12-19):
[related_work.md](related_work.md), "How Products Inspect An Object", holds
how industrial drones are given their object, what they know of the place
and how they find it, with nine proposals for this mission: the box and the
distance stay; a taught inspection repeated frame by frame on the saved map;
a reference picture for the framing; a cylinder beside the box; a fiducial
at the start; coverage shown to the operator; the scan's volume as a fence.

**Before the following of a target is designed** (the owner's word of
2026-12-19): [related_work.md](related_work.md), "How Products Follow A
Moving Object", holds how police and consumer drones are given their target
and hold it, what makes a follow reliable (a tag on the target), the
standard's messages for it, and eleven proposals: the operator marks the
target in the picture through the camera protocol's track commands; a
target that reports itself first, the use nobody disputes; the thermal core
and the moving layer as what sees a person without a network; where each
part of the stack falls on the mission; a continuous objective, visibility
as a cost, a law for the lost target and a standoff from a body.

**The following's planner interface and its acceptance course, taken as the
design** (the owner's word of 2026-12-23). Two of its ideas come from the
work of others and are credited here once that work is published; the text
is this repository's own, and no code of theirs is taken. Nothing is built.

- *The continuous objective.* The navigation objective may say that its goal
  is a sample of a moving target's follow point, with the target's identity:
  an objective that says so with no identity is refused. The route to such a
  goal ends in continuation and not in a stop, and a new sample that moves
  the goal past the replan distance asks for a route planned for it, the
  route under execution flown until that one replaces it. No sample for a
  time turns the objective into a stop at its last sample, said in the
  navigation health. The objective may carry the target's position and
  velocity at its stamp, for a stop at the target's speed and a standoff
  from its predicted path. Every law of the planner holds as for any goal
  (the invariants, the clearance laws, the stop): the target is a goal that
  moves, as item 50's text has it. The number of the lifetime and the
  standoff are measured here.
- *What publishes it* is the mission's: the moving layer's track of a warm
  body (K64 to K66, K87) for a person, with no network; a class in a
  picture is item 50's.
- *The acceptance course*, built here from Fuel's models under their own
  licences ("Hatchback red", "Walking person") by a scenario at launch, as
  the inspection's object is: a target that accelerates, turns, stands,
  starts again and runs a long straight at a walking to a driving pace, the
  lengths set when the course is built; then the same among others of its
  like (cars of its colour, people on foot). Measured by the truth: the
  distance to the target against the standoff asked, the time the target is
  in the camera's field, the re-acquisitions after a loss and their time, a
  wrong target followed (none), no contact, and a standing target not
  followed as a moving one ("it moves" is decided with a hysteresis).
- *The target moves as a target does* (the owner's word of 2026-12-23).
  It goes through the location on a natural, smooth path: along its
  passages from one place to another, round its corners on arcs, at a pace
  that changes, with a stop here and there. It does not walk to and fro on
  one line and does not zigzag on the spot: a following proven on such a
  target is proven on nothing a vehicle would meet. The path is laid by a
  seed through the world's free space, its curvature and its acceleration
  bounded to a person's or a car's, and its length is the location's and
  not a room's.
- *What the course needs first:* a body that moves on such a path in the
  simulator (item 21's walking bodies go to and fro on a line; a path with
  arcs through the location is new), and for a car an open-sky speed (item
  39).
- *Left to the open sky's world* (item 63): a floor above the terrain and a
  centering that knows the ground, each measured there before anything is
  built.
- *The distance asked is soft, and the sight comes first* (the owner's word
  of 2026-12-25). The command carries the distance the vehicle keeps from
  its target (4.0 m when none is named); the vehicle does not close on the
  target. The order is: the safety laws (the invariants, the clearances,
  the body's law K66), then seeing the target, then the distance. A target
  that goes round a corner is not backed away from for the distance's sake
  and lost from sight: the vehicle comes to where it sees the target,
  nearer than the distance and never nearer than the body's law, and takes
  the distance again when a place at that distance sees the target.
  "Seeing the target matters more than holding the distance at any price";
  no latch and no rule by history.
- *In stages* (the owner's word of 2026-12-25, on the agent's proposal).
  First with the sensors as they stand: the thermal core looks forward
  along the nose, 57 by 44 degrees, so the following is flown indoors,
  about level with its target, and the nose is turned both to where the
  vehicle flies and to what it follows. That stage measures what the
  missing gimbal costs: the share of the time the target is out of the
  frame with a free line of sight to it, the nose turned along the motion.
  Then, a stage of its own: a camera on a gimbal (the model with the
  thermal core and a camera, MAVLink's gimbal protocol, a pointing law on
  the target's predicted place, the body's range by the ray and the floor
  or by the lidar where the pair does not look), with which the view no
  longer depends on the heading; after it the following from a height over
  open ground (item 63's world), the picture a police drone gives, and the
  top of an object in the inspection ([missions.md](missions.md), the
  inspection's limits).
- *What motion in the picture can add* (read on 2026-12-29): a detector of
  what moves, on the picture alone, is a second witness for a target that
  crosses the view and not the first one for a target followed from
  behind; here the background's motion would come from the range and the
  pose and not from a fit ([related_work.md](related_work.md), "Read On
  2026-12-29").

**A warehouse's stock count as a mission** (the owner's idea of
2026-12-19): item 65, a proposal with its stages; how the products do it is
in [related_work.md](related_work.md), "How Products Count A Warehouse's
Stock".

**The dock: a landing on a marker, a charge, a takeoff on command** (a stage
of this item; the owner's discussion and draft of 2026-12-20, entered on
2026-12-23 with its sources opened). A proposal: nothing here is built or
measured, and the thresholds are the owner's to set.

*Why.* The dock is the third of the parts this item names as shared by
every mission, beside the station (item 59) and the fleet (item 48): a
vehicle that flies unattended comes back to one to charge. PX4's own
precision landing does not serve this stack. Its guide (read on 2026-12-23)
says "Precision landing is only possible with a valid global position", and
the simulation it describes is Gazebo Classic with the IR-LOCK beacon; this
stack flies with no satellite signal on Gazebo Harmonic. On PX4's forum the
feeding of a landing target from ROS 2 ends without a working answer (thread
39687, 2024), and a landing on a moving target has no maintainer's fix: "the
loose consensus is that this feature should exist outside of the flight
controller firmware" (thread 47613, 2025-10). A landing on a marker with a
satellite signal is shown in the open already (FOSDEM 2026, "Precision
Landing with PX4 and ROS 2 using Aruco Markers", by PX4's maintainers), so a
marker alone is nothing new; without the signal, and measured, it is. Here it
is a mode of the mission monitor, as the patrol is, ordered through item
59's interface ([related_work.md](related_work.md), "Open Problems Read On
2026-12-20").

*The mission.* The order names a dock (its place in the map frame, laid
with the world or from its tag seen once). Three phases:

1. **The leg** to a point over the dock at a height h_a, by the planner, as
   "fly to a point" does.
2. **The acquisition.** The dock's tag in a camera that looks down; the
   dock's pose in the map frame filtered over frames. If the tag is not
   seen within T s, a square spiral at h_a, at most N turns; else a landing
   where the vehicle stands (K30), reported as a dock not found.
3. **The final descent.** The horizontal error to the pad held under e_h by
   the tag at every frame, the descent by K30's law. The vehicle climbs
   back to h_a and tries again when the error passes e_abort or the tag is
   lost for t_lost below h_lost; after M tries, a landing beside the dock
   (K30), reported.

*The charge.* The dock confirms a charge only when the vehicle stands on its
pad with the contacts within their tolerance (by the truth: the pose within
c of the pad's centre, the yaw within ψ), at rest and disarmed. In the
simulation the confirmation restores the battery whose time left turns a
mission home (K32). A charge confirmed with the vehicle off its contacts is
the failure this stage counts first.

*The takeoff on command.* K29 holds: the stack never arms. The pilot (the
evaluation pilot in the simulation) arms on the station's command, and the
mission goes on from the pad.

*Every attempt is classed by its dominant failure* (by the truth): (a) the
dock's pose estimate, off the truth by more than x; (b) the final approach,
the estimate right and the touchdown off; (c) the charge's confirmation, on
the pad with the wrong state.

*What does not exist yet:*

- **A camera that looks down, and light for it.** The camera block carries
  one with a rangefinder; item 41 recorded it on 2026-12-20 as a source for
  the axis the lidar's scans do not observe and found it unfit there (K129):
  under the vehicle's light, which looks forward, its frame reads a mean of 4
  to 6 of 255. A pad in the dark is therefore lit by the dock itself, or its
  tag is one a dark frame reads (a lit or a retroreflective tag under a lamp
  beside the camera): which, is this stage's first measurement. Its cost in
  the renderer's real-time factor is measured with it.
- **A pad in the worlds.** A dock model with an AprilTag 36h11 (the bundles'
  Fiducial model is CC0-1.0, [environment_candidates.md](environment_candidates.md))
  and its contacts drawn, its pose in the truth; placed by the scenario at
  launch, as the inspection's object is.
- **A landing on a pad under A9.** A9 excepts a landing on the ground or a
  floor; a dock's pad is neither.
- **The harness for attempts.** An attempt is short: a start drawn with a
  seed 3 to 10 m from the dock and 2 to 6 m up, at any bearing and yaw. A
  series of 300 is a night on the development host (an estimate, to be
  measured in stage 0).

*Stage 0* (measurement, no mission): the tag's detection range and pose
error in the camera from 1 to 8 m up on both sets, in the dark with each
candidate light; whether PX4's precision landing accepts a global position
whose origin is set over MAVLink with no satellite (read in PX4's code: if
it does, it is the baseline this stage's mode is measured against); the
harness and the time an attempt takes. *Stage 1:* the pad's model, the
camera on both sets, the charge's model. *Stage 2:* the three phases, the
charge and the takeoff, ordered through item 59.

*Measurement and completion, proposed for the owner to set* (a requirement
of the specification, as R10 and R11 are for the patrol and the
inspection):

- **Success.** An attempt succeeds when the vehicle is disarmed on the pad
  with its contacts within tolerance and the charge confirmed, by the truth.
- **The success rate.** "At least 0.98" is claimed only where the lower
  bound of the rate's 95 percent Clopper-Pearson interval reaches it: 300
  attempts with at most one failed (0.982), or 183 with none (0.980). The
  draft's 150 with none reach it by the one-sided bound alone (0.980; the
  interval's lower bound is 0.976). A hundred attempts do not tell 0.92
  from 0.98 (92 of 100 spans 0.85 to 0.96, 98 of 100 spans 0.93 to 1.00;
  Fisher's exact test on 8 failures against 2 gives p 0.10).
- **No false confirmation:** no charge confirmed with the vehicle off its
  contacts, in any attempt.
- **Recorded, not required:** the touchdown's error by the truth (median
  and 95th percentile), the time to dock, the missed approaches recovered
  and their time.
- **No contact** other than the landing's (A9 as the owner amends it), on
  both sensor sets, the failures classed (a), (b) or (c) in the series'
  table.
- **One page of record** when the series is flown: the problem, the set-up,
  the table before and after with its intervals, the failures by class, what
  was changed one thing at a time, the limits, and the one command that
  reproduces it.

*Not in this stage:* a dock on a moving platform; several vehicles sharing
docks (item 48); a dock's own hardware (its contacts, its weather cover).

*To be decided by the owner:* whether the stage is opened; **A9**, whether a
landing on a dock's pad under A9's same measures is a landing and not a
crash; the camera that looks down built for the dock on both sets, with its
light; that K29 stays as it is, the pilot arming on the station's command;
PX4's precision landing as the baseline, if stage 0 finds it can run
without a satellite.

**The patrol is not flown any more** (the owner's decision of 2026-12-23):
"it is an ordinary flight to a point". Its laps are goals given one after
another over one memory, which the acceptance's flights and the
inspection's passes fly already; on the stereo set one patrol is 23 to 34
minutes of simulation and 33 to 47 by the wall. The mode, its unit tests,
R10 and the flights recorded above stand; no series, fix or release flies
a patrol.

**No demonstration video of the patrol or the inspection** (the owner's
decision of 2026-12-18). A vehicle flying through points given beforehand
shows nothing worth a video. A video of a mission is recorded when both of
these exist:

1. the following of a person: the vehicle is tied to the person and keeps to
   them (this item's "following of a target", not begun);
2. a mission ordered as an operator would order it: the task given in the
   station's own panel (item 59, stages 1 to 3; today the operator is a
   script), the target named by a place (a GNSS position or another
   reference, not decided), the vehicle flying there, detecting the target
   itself and then surveying or inspecting it.

What detects the target is open: the thermal core finds a warm body today
(item 21); a class in a picture is item 50's network, which is proposed to
the owner and added only on the owner's word.

## 48. The Fleet Layer

**Type:** fleet, a hybrid of central tasking and decentralised execution
(the terms below); the continuation of item 15 (the owner's discussion of
2026-11-09).

**The terms, and what is planned by them** (the owner's discussion of
2026-12-14, recorded on 2026-12-18). What tells a fleet from a swarm is
where the decisions are taken, not whether the vehicles talk: in a fleet a
centre decides and the vehicles execute; in a swarm each decides from its
own data and its neighbours' and no centre exists; a formation keeps a
geometry. A show of lights is the opposite of a swarm. What this roadmap
plans is the usual hybrid, central planning with decentralised execution:
the avoidance between vehicles is decentralised already (item 6: each
vehicle chooses its own manoeuvre from the others' intents, no centre), item
15 makes it survive a radio channel and shares the memory between vehicles,
and the station of item 59 is the centre that hands out tasks. What a swarm
would add and this item leaves unsaid is the decision without a centre: who
surveys which part, who is in the group and who takes a lost vehicle's
part, and how two halves of a parted network avoid surveying the same
place. Proposed for this item: while the link holds the station assigns;
when it is lost the vehicles reassign among themselves over the mesh (an
auction, or consensus-based bundles), so that the honest description is "a
fleet that works as a swarm without its link". The word "swarm" is used for
this project only when that exists.

The task: a joint survey in SubT's manner. The fleet's coordination (the
division of the area, membership and failures, behaviour that knows the
link), its transport (Zenoh) and the channel's model (`tc netem`) are a
project of their own; here stay the merging of maps, the closures between
vehicles (after item 41), the frontiers, and a narrow adapter "vehicle to
fleet" (state, health, a goal or an area, submaps, events). One interface and
three kinds of vehicle behind it: the full stack in Gazebo (two), PX4 SIH
with simplified perception (tens), a light vehicle on the truth grids of
Urban, Cave and Finals with an ideal lidar (hundreds).

## 50. Recognition By An Open Neural Network, As A Hint

**Type:** perception; a proposal for the owner's decision only (the rule of
2026-11-17: a network may be proposed where it is radically better than a
program, an open one that is not trained here; the agent never adds one
itself). **Amended by the owner on 2026-12-23:** the agent adds a network
where the owner has allowed it or asked for it, and only there; without
that word it proposes, as before.

**The agent's recommendation, recorded at the owner's word (2026-12-23).**
Not now: no mission that is built needs a network, and a person is found
without one, by the thermal core (item 21). The first need is item 47's
following of a car or of a body that is not warm. Then: the detector D-FINE
in its small variant (Apache-2.0) with the tracker ByteTrack (MIT), run
through ONNX Runtime; RF-DETR (its Nano to Large models, Apache-2.0) as the
second choice. Not Ultralytics' YOLO models (AGPL-3.0). A target named in
words ("the red car") would take an open-vocabulary model (Grounding DINO,
OWLv2): heavy, and not proposed for the onboard computer.

**Before a network is integrated** (the owner's word of 2026-12-23; neither
is done for any candidate):

1. Its cost is measured on the computer it would run on: the share of the
   cores and of the GPU, the memory, the rate it holds beside the stack, and
   what it takes from the real-time factor of a flight (R6; the CPU rule).
2. The licences are read in their files, not named from memory: the code's,
   the weights' and the data's the weights were trained on, each fit for a
   product under MIT.

Then the proposal goes to the owner with those figures, and the model is
kept by the rule below (fetched by a script with its sha256, never under
git).

Where a program is nearly impossible: the class of an object (a person, a
car, a door) in a picture. Uses: item 21's bodies that are not warm and its
doors, item 47's target and search. The network's answer is a hint to the
memory's layers and the mission, never the law of safety: the invariants
stand on measurements. To propose: the task, the model and its licence, its
cost on the onboard computer (R6), what it replaces.

Where it is worth proposing: an object detector as a hint, for the target to
follow and the search of item 47, and for item 21's doors and cold bodies.
The candidates carry a permissive licence, which the project's MIT needs
(RT-DETR, YOLOX, NanoDet: Apache-2.0); the popular YOLOv8 and YOLO11 are
AGPL-3.0 and cannot be taken. The licences are named from memory: each is
read in its repository, with the licence of its weights and of the data they
were trained on, before a proposal. Where it is not: the depth, the pose
estimate, the control and the laws of safety. The loop closure of item 41
takes the classical way first (what item 41 names); a learned place
recognition only if that fails by measurement.

**The licences, read on 2026-12-06** in the repositories (GitHub's licence
field and the licence files; a model's weights and the data they were
trained on are still read one by one before a proposal). Can be taken:
YOLOX (Megvii, Apache-2.0), NanoDet (Apache-2.0), RT-DETR (`lyuwenyu`,
Apache-2.0; Ultralytics' packaging of it is AGPL), RF-DETR (Roboflow:
Apache-2.0 for the package and the Nano to Large detection models; the Atto,
Femto, Pico, XL and 2XL of its "plus" package are under PML 1.0, not
permissive), D-FINE (Apache-2.0); the tracker ByteTrack (MIT). Cannot:
Ultralytics' YOLOv8, YOLO11 and YOLO26 (AGPL-3.0 for the code and the
models, or its enterprise licence), YOLOv10 (AGPL-3.0), YOLOv9 (GPL-3.0),
BoxMOT's trackers (AGPL-3.0); DUSt3R, MASt3R and MASt3R-SLAM are CC BY-NC-SA
4.0, for no commercial use.

**How a model is kept (the owner's rule of 2026-12-06).** No weights under
git, whatever their licence: tens to hundreds of megabytes of a binary that
its publisher already hosts. A model is fetched by a script from its
publisher's release with a recorded sha256, as the environment assets are,
and the document says where from and how. A model whose licence does not go
with MIT may be used so for an experiment on one's own machine and is not
published here: the document then says that the model stands under another
licence and is downloaded by the user, with the instruction. The agent's
amendment: this holds for a research licence (allowed for an experiment,
never for the product of R6), and does not lift a copyleft: code written
against an AGPL library or its models and distributed or served with them
falls under AGPL as a whole, whoever fetched the file, so what is meant for
the product stays with the permissive candidates.

**How a detector is wired** (from a walkthrough of a stack that follows a
person: Techlab, "Build a Human-Following Drone", 2026-05; PX4 SITL, MAVROS,
YOLOv8 with ByteTrack, an image-based follower; its code is not released).
What is worth taking is not its model but its plumbing:

- A detection is not a track: a detector's boxes carry no identity from
  frame to frame. The lock on a person stands on a tracker's identity.
- A gate of plausibility before any box is trusted: a confidence of 0.45
  (at the usual 0.25 a shadow is a person), a box at least 5 percent of the
  frame's height, a standing body's shape (no square, nothing over five to
  one).
- The lock in three steps: the locked track is in the frame; it is gone and
  the nearest candidate within 35 percent of the frame's width of its last
  place takes it over, any farther is refused; no lock, the most confident
  candidate. The lock is dropped after 2 s without a candidate.
- The contract of the node: six numbers a frame (the centre, the size, the
  confidence, the track's identity), in shares of the frame and not in
  pixels.
- Its follower flies by the image (a yaw rate from the horizontal error, a
  forward speed from the box's size), with velocities in the body's frame,
  the box's rate as a slope over stamped history and never a difference of
  two frames, and the yaw and the sideways motion never at once.

For this stack: one more node that reads the camera, where the thermal core
stands (whose warm class is a program), running a permissively licensed model
through ONNX Runtime or TensorRT; it publishes the class and the track of a
body the moving layer already holds by measurement (K64 to K66), and neither
certifies free space nor takes a body off. Item 47's following is not flown
by the image here: the pair's depth gives the body's place in the map, so
the target is a goal that moves, under every law of the planner. The model's
cost on the onboard computer is measured before it is proposed (R6).

## 51. Recorded Data Instead Of More Simulated Realism

**Type:** validation; the continuation of item 25.

SubT-MRS (real smoke, darkness, a thermal camera) against the models of items
17, 18 and 22; an aerial set with a camera looking down, GNSS and a lidar for
item 39's stages 3 and 4; stereo matching on Middlebury and RGB-NIR pictures
(naipi11's); calibration as a procedure (Kalibr on a target in Gazebo, the
extrinsics and the time offset estimated online).

Proposed on 2026-11-22 (the owner's discussion): recordings of our own, from
a stereo camera with an IMU carried by hand through a building (the Orbbec
Gemini 335L by the owner's reading of the price lists on 2026-11-23, $359:
USB for a laptop, a global shutter, an IMU, a 95 mm baseline;
[hardware_builds.md](hardware_builds.md)). The
estimator and the memory then run on our own sensors before any vehicle
exists, as they run on item 25's recordings, and it is the cheapest answer
to "simulation only". The purchase is the owner's.

## 52. The Code's Hygiene

**Type:** engineering.

`production_mppi_node` cut by meaning (one class in 37 files); an ablation of
the K rules, and those that change no outcome removed; the fault relays of
the simulator in Python measured for the jitter they add to the streams
(item 36) before any is rewritten.

**Reworded by the owner on 2026-12-18** (the agent's proposal of
2026-12-08). The ablation was "on the held-out worlds, one rule off at a
time": with 126 rules that is hundreds of series, and one flight a rule
decides nothing. It is now: the kept flights' logs are counted for the rules
that never acted; only those are switched off in flights; a rule whose
switching off changes no outcome is removed. The node's cut stands as it
was, with its condition written: the outputs on the kept bags are the same
after the cut (`tools/gates.sh --replay`).

**The relays' jitter, measured on 2026-12-07** (`tools/relay_jitter.py`, on the
recorded streams of r4867, two runs of each; `957c18b5` to `89ce1e0d`). The
Python IMU relay added 0.22 ms at the median and 0.75 ms at the 99th
percentile to a stream of 250 Hz, at 12 percent of a core; the satellite
relay 0.33 ms at 1.4 percent; the frame relay 13 ms a frame of 3.7 MB, most
of it the transport's own. None lost or reordered a message beyond its
schedule. They were then rewritten in Rust by item 56's order (the IMU relay
0.09 ms and 2 percent of a core; specification A16). The node's cut and the
ablation of the K rules stand as they were.

**The node's cut, the rule index and the count of the rules that act,
2026-12-26** (the goal of 2026-12-18 on CI and the code's hygiene, part 2;
`df2f34e3` to `f12aa412`). Not yet in a release (after v0.11.0). The item is
met in the owner's wording of 2026-12-18; it is recurring and keeps its
place.

- **The node is cut by meaning.** The four subsystems the register's row
  named are classes of their own in their own files, each given the node's
  state it needs as references and calling back through functions, none
  including a header of the node: the diagnostics and their formats
  (`ProductionMppiDiagnostics`, `df2f34e3`), the world's inputs and the
  distance fields (`ProductionMppiWorldInputs`, `b3cc70a4`), the flow of the
  mission's goals (`ProductionMppiMissionFlow`, `67ac0078`), the holds and
  their leases (`ProductionMppiExecutionHolds`, `8d30ab43`). The node keeps
  the ROS boundary and the planning tick: 21 sources and 7605 non-blank
  lines where it was 32 and 11 571, and no `_internal` or `_impl` header
  opens its state. The condition held at every cut: both kept records
  replayed to the base's poses (0.016 and 0.023 m at p95) and the base's
  tick (13.8 and 11.1 ms at p95 on a quiet host; beside another load on the
  same GPU the tick reads 16 to 19 ms with nothing changed, which is why
  `tools/replay_when_quiet.sh` exists). The branches no record executes were
  executed apart: the static map by a replay with the map on, the objective's
  channel by a replay with an objective published by hand, the goal's capture
  and the change of leg by a short flight to two goals with no GPU. Urban
  five and five after the last cut: no failed line (r5887 to r5896, 1.473
  and 2.376 m/s).
- **The rules are in order** ([rule_index.md](rule_index.md)): one row for
  each of the 130 rows K of the specification, with its kind (execution 98,
  document 22, acceptance 6, tool 4), its place in the code, its test and
  its signature in a flight's records, kept by a script test. Every rule of
  execution has a signature: 85 were in the records already, 13 got a
  counter in their node's status line, a field of the tick record or a line
  (`d97f29a3`, `632c5caa`, `e4455189`, `b685ac68`). No rule was found absent
  from the code; one row of the specification (K25) had lost its ID's cell
  and was put right. Urban five and five on the signatures: no failed line
  (r5898 to r5907, 1.409 and 2.369 m/s).
- **The ablation in the owner's wording: no rule is removed.**
  `tools/rule_activity.py` counted every signature over the 968 kept flights
  (404 of them counted by a series or a kept mission check): 96 of the 98
  rules of execution acted in a flight, 87 in a counted one. The eleven that
  read nought among the counted flights: the battery's, the light's and the
  fault ladder's (K11, K12, K14, K19, K28, K32), which hold a rare case and
  acted in the flights that carry it; smoke's and the dark hall's (K38, K44,
  K46), whose scenarios are flown outside a series; the external PX4 mode
  (K91), a switch no kept flight sets; the heading by the magnetometer
  (K133), whose signature is a day old and whose flights since carry no
  field. None is a rule whose condition could arise and that did not act, so
  none was switched off in a flight and none removed. Not verified by a kept
  flight: K91 and K133. What the count cannot say: a standing law's
  signature is in every tick, so its count says the code ran, not that the
  rule changed an outcome; an ablation of those is the flights the owner's
  wording set aside.
- **Found on the way.** A short flight of CI crashed at liftoff on the
  second cut's commit, and the cut had no part in it: the simulated
  autopilot, starved of CPU, lost its level on the pad and the lidar
  estimate followed it. Such a flight is void since (specification A18,
  `39566ced`), and the register carries the row on a stack that arms on an
  estimate moving on the pad.

**After it, 2026-12-27** (the owner's word of 2026-12-26; not yet in a
release, after v0.11.0). Three things the record above left:

- **The standing laws are counted where they change a tick.** Six rules
  (K9, K17, K27, K68, K75, K89) had signatures that stood in every tick, so
  their count said the code ran and not that the rule decided. Each has a
  signature of its own event now: the frame's share under one, the yaw rate
  handed other than its sample's, a clearance the height's error bounded, a
  stop charged less than level flight has, the open sky's promise taken, the
  renewal promise over its floor. Their first count is owed with the flights
  below.
- **No flight is begun on an estimate that moves on the pad** (specification
  K136, the register's first option): the offboard withholds its stream from
  a disarmed vehicle whose estimate reads a speed, and the autopilot takes
  offboard only with the stream. What the register keeps: the time between
  the arming and the liftoff, and the external mode.
- **The gate's verdict names its tree** (the idea below, built).

Owed and not flown on 2026-12-27, to be flown with the next goal's flights
(the owner's word of the same day: one series for these and the safety
filter of item 44): a start on a host short of CPU for K136, a flight in the
external mode and a tunnel flight on the lidar with the camera block for the
two rules no kept flight verifies (K91, K133), Urban five and five, and the
count of the rules again.

**The gate's verdict tied to what it judged** (an idea from
`fujitatomoya/ros2-agent-kit`'s evidence ledger, [related_work.md](related_work.md);
recorded on 2026-12-18; **built on 2026-12-27**: `tools/tree_hash.sh`,
`log/tools/gate_tree.txt` written by every way of `tools/gates.sh` before its
flag, and `tools/release_check.sh`'s line "the last gate judged the tree
that stands"; not yet in a release, after v0.11.0). `log/tools/gate_flag.txt` read `X=0`
and nothing else: it does not say which tree was green, so a flag left by an
earlier gate satisfies `tools/release_check.sh`'s "the last gate is green"
on a tree no gate has seen, and an agent that reads the flag after a
compaction cannot tell either. The way, size S to M: the gate writes beside
its flag the hash of the tree it judged, and the release's check compares it
with the tree it stands on. The tree's hash and not the commit's, because
the gate runs before the commit it permits (`git write-tree` over a
temporary index of the working tree, taken after `make format`, which
changes files; after the commit it equals `HEAD^{tree}`). The flag's own
line stays `X=0`: the goals, the documents and the tests read it so.

## 53. The Open Sky Beyond 10 m/s

**Type:** navigation; the continuation of item 39 stage 5 (R8's aim is 20).

What bounds 10.2 m/s today: three goals in 1.5 km with a stop at each, the
climb to the leg's level and the descent, the airframe's 15 m/s, the lidar's
35 m. Ways: a backup trajectory that always stops inside known free space
while the main one flies on (SUPER's idea), goals passed without a stop,
longer legs, the airframe's envelope (item 30).

## 54. A Survey's Map Proven By A Blind Flight

**Type:** validation of item 11 (the owner's proposal of 2026-11-17).

A vehicle with its perception off, GNSS on and a survey's map as its only
world flies point to point inside the mapped volume: every contact is the
map's error. Today the maps are checked against the truth grid
(`tools/survey_map_check.py`) and flown as the memory's first content with
the sensors on (K71), which hides a wrong map behind what the flight sees.
Needs the planner's static mode to certify a route on a survey's map
(`static_world_mismatch`, r3187, r3188) and a margin for the GNSS error.

## 55. The Vehicle Yields

**Type:** safety; from item 21's register row "no retreat without a route".

A vehicle the body's law has stopped where no way over the body or round it
is certified stands in the body's way. Whether the vehicle should move at
all (who moves gives way) and, if so, a short retreat certified by its
clearance alone, are to be decided with the owner.

## 56. The Stack In Rust

**Type:** architecture; a proposal for the owner's decision (the discussions
of 2026-11-09 and 2026-11-17). Not started, and not to be started before a
release or before the first hardware: it is months without a new capability
and every acceptance flown again.

**The owner's direction of 2026-12-23: Rust first.** It takes the place of
"a proposal" and of the wait above. The owner's first condition stands (the
new code no less performant than the old, by the order of every rewrite
below).

- Rust has priority over C++. What is new is written in Rust wherever Rust
  serves it better than C++.
- C++ keeps only what has to stay in C++, such as what is bound tightly to
  the official PX4 and ROS libraries. Known today: the offboard node's
  registration as a mode of PX4's through px4-ros2-interface-lib (K91) and
  the CUDA kernels, called through a C interface as this item has it; what
  else, each rewrite's first step says by reading and measurement.
- The strategic aim: the whole stack in Rust, but what is better in C++.
  The volume is no concern and there is no hurry. The aim is kept in view
  at all times and not dropped: a module is rewritten along with the work
  on it, or as a part of a goal of its own.
- By stages, the smaller and the simpler first.
- "The rest gradually or at once" was left to the agent: **gradually
  between processes, at once inside one.** A process is the unit of a
  rewrite. It has messages at its border and replays the kept bags alone
  (K62), and it is switched whole, its libraries with it: a node half in
  each language is what the audit of 2026-11-29 warned of. The order is by
  process and by size: the echelons below as they stand (the replay tools,
  the mission monitor and the survey's node; the cooperative coordination
  with item 15's rework; the orchestration by need alone); then the nodes
  that are processes of their own, the smaller first (the thermal core's,
  the obstacle memory's, the two estimators'; the stereo depth's node is a
  wrapper of OpenCV and is weighed in its turn); last the planner's and
  the MPPI's processes, each whole, the kernels as they are. The decision
  of 2026-12-06 that the numerical core stands in no echelon "for now" is
  thereby answered as to whether (it is rewritten) and stands as to when:
  after the echelons, a process a goal, that process's acceptance flown
  again.
- The mission monitor is the first of the working nodes (the agent's
  proposal, agreed by the owner on 2026-12-23): its window is now, K132
  and K134 settled and the dock and the following not yet written, so that
  the new modes are written once and not in C++ and then again. The survey's
  node follows it; the replay tools go along.
- The second echelon, the onboard cooperative coordination, is a goal of
  its own with item 15's rework, and not a port made before it (the owner's
  word of 2026-12-25 to place it; the placing is the agent's): the rework
  replaces the exchange that code is built on, so a port made first would
  be written twice; the cooperative traffic is not flown before item 15
  (the acceptance's rule), so the first step of a rewrite, the module's
  results recorded, is that goal's own first stage; and the adapter inside
  the MPPI node moves only with that node. It follows the first echelon's
  goal, which leaves the guide to Rust and the first working nodes in it.
  Inside that goal the port comes first, the agent's and the referee's
  processes with the same behaviour proven on a record of the mission as
  it flies today, and what item 15 adds is then written in Rust once.
- The analysis tools under `tools/` stay in Python (the agent's reading of
  "what is better in C++ or elsewhere stays": they do not fly, and they
  stand on NumPy).
- No guide to Rust in this repository exists yet (`docs/cpp_best_practices.md`
  has no counterpart): it is written with the first node rewritten, from
  what the two Rust packages already hold to (the gate's format, clippy
  with every warning an error, the lock files under git, permissive
  crates alone).

What was measured on 2026-11-17 (b0c47576): 137 thousand lines of sources and
58 thousand of tests in `drone_city_nav`; of its 615 source files 75 use
`rclcpp`, 21 Eigen, 7 OpenCV and 6 are CUDA. The stack is its own logic far
more than it is its libraries, so the libraries are not what a port costs:
the volume is, and behaviour settled by some 3800 flights.

What makes it a sound solution and not a patch:

- **Node by node.** A ROS node is a process with messages at its border; a
  node in Rust beside nodes in C++ is an ordinary architecture. Never half a
  class in each language with calls across on every tick, and never a line by
  line translation, which is C++ in Rust's syntax without its guarantees.
- **Proven by the replay.** A ported node replays the recorded bags
  (`tools/gates.sh --replay`, K62: the poses within 0.05 m at the 95th
  percentile, met on both sets since 2026-11-05) before any flight; a
  difference in the order of floating-point operations changes a flight, and
  without the replay every step would cost a series. The replay proves the
  estimators and the memory (`tools/replay_memory.sh`); the replayed planner
  steers a recorded vehicle that does not answer it (K62), so a ported
  planner is proven by the replay up to its first difference and then by
  flights.
- **Where the language pays.** The ownership and the versions of world
  snapshots between threads, which much of the execution code is about, are
  what Rust checks at compile time.
- **The CUDA kernels stay** as they are, called through a C interface.

What stays awkward: ROS 2's Rust bindings are the community's, and the PX4
messages have to be generated for them; Gazebo's plugins are C++ only, so the
simulation side stays in C++; a second set of quality rules and gate checks;
the onboard image for arm64. An estimator with a pose graph written in Rust
and speaking ROS 2 without the C++ bindings exists (visloc-rs, over RustDDS;
[related_work.md](related_work.md)), though by its README not yet tried
against a ROS 2 installation or on a robot: it shows the port is possible,
which was not this item's question; the volume and the acceptance flown
again are.

The order, if it is taken: the new processes first (item 44's flight
supervisor, item 48's fleet layer, item 59's ground station), then the small nodes
with no heavy mathematics (the thermal core, the survey mission, the mission
monitor), and only then the memory, the estimators and the planner, each
behind the replay.

**The owner's discussions of 2026-11-25 and 2026-11-27** (recorded on
2026-11-28). Nothing that exists is rewritten: the estimators, the MPPI, the
planner, the memory, the distance field and the stereo are a numerical core
settled by rules and series; the PX4 adapter and the external mode stand on
a C++ library; item 61's libraries are for people who write C++. Rust is
for new processes with a clean border: item 44's flight supervisor first,
then item 59's station and item 48's fleet layer. The supervisor is rebuilt
as a process whatever its language (the ladder of K90 lives in the offboard
node today), so its language is a choice a measurement can inform. That
measurement is a spike and not this item's start: rclrs 0.8 (ros2_rust;
Apache-2.0; bindings for Jazzy with actions, parameters, timers and async;
"no stability guarantees for the moment" by its README, lifecycle nodes not
named) built in the dev image, the Rust bindings generated for `px4_msgs`
(some two hundred messages) and the package's own messages in the same
workspace, and a node that reads the autopilot's status and publishes a
heartbeat. It answers whether the generation works and what it adds to the
build; if it does not, the supervisor is C++. The first Rust component pays
for every later one: a second toolchain in the image, `colcon-ros-cargo`,
the messages' generation, the gate's checks. The simulation's orchestration
(bash and Python, where the forks found the operational defects of item 43's
points 6 and 7) is a later candidate, and only if the scripts begin to
hinder. The fault relays in Python are rewritten only by item 52's
measurement of their jitter. A contribution to ros2_rust discloses
generative tools (`Assisted-by:`, its `docs/AI_POLICY.md`).

**The audit of 2026-11-29 and the owner's plan of 2026-12-06** (recorded on
2026-12-06). The audit (the owner's discussion, on `741762f2`) went through
the modules that would be written in Rust were they begun today, and found
about half of them existing in C++, Python or bash. Its conclusions, with
which the agent agrees: the new processes are written in Rust (the
supervisor after the spike, the station, the fleet layer, later the firmware
of a synchronisation hub, on Embassy, when there is hardware); the
simulator's fault relays are the best first rewrite and the pilot of the
toolchain, before the supervisor (small, isolated, tested, a topic in and a
topic out, in the IMU's stream at 1000 Hz, and a mistake in them risks no
flight's safety; they answer the spike's questions: `colcon-ros-cargo`, the
messages' generation, the gate's checks); the orchestration is not rewritten
whole (552 script tests and every acceptance stand on it), and if its
operational defects go on, one small binary for the management of processes.

The owner's plan goes further than the audit and replaces "nothing that
exists is rewritten" (2026-11-27) for the modules of its list: they are
planned for a rewrite in echelons by size, the first of 5000 lines and
under, the second under 10000, the third under 15000. Non-blank lines of
sources, measured on `63ee9fc2`:

| Module | Today | Lines (tests) | Its border | Echelon |
|---|---|---|---|---|
| The simulator's fault relays (GNSS, IMU, camera frames) | Python | 646 (176) | processes, a topic in and a topic out | 1, the first of all |
| Records and replay: the replay tools | C++ 486, bash and Python 585 | 1071 | tools run offline; rosbag2 does the work | 1 |
| The mission layer: the survey mission's node 1730 and the mission monitor 1201 | C++ | 2931 | two processes of their own | 1 |
| The mission layer's waypoint and goal libraries | C++ | 1454 | compiled into the MPPI node | none: they move only with that node (the owner, 2026-12-06). The audit counted the layer at 6 thousand: its search for "mission" also met "admission" |
| The onboard cooperative coordination (the passage, space and time, the agent, the referee) | C++ | 5204 (1127) | nodes, and an adapter inside the MPPI node | 2 |
| The simulation's orchestration: 126 bash scripts 5041, the launch's Python 3425, and the Python of the checks | bash, Python | 8466 and the checks | the host's side | 3 (over ten thousand with the checks, the audit's count) |
| The obstacle memory 4435, the occupancy grid 1516, the distance field 2976, the persistent D\* Lite 8531 | C++ | 17458 (6683); 12 thousand by the audit's count | the memory is a node; the grid, the field and the planner are libraries inside the planner's and the MPPI's processes | none for now (the owner, 2026-12-06): over the third echelon's bound as one module, and not cut into parts to fit an echelon; decided after the first two echelons have shown what a rewrite gains |

**The condition, the owner's and the first of all: the new code is no less
performant than the old.** The order of every rewrite:

1. before it, the module's results are recorded;
2. it is rewritten;
3. after it, the same results are recorded;
4. where they are worse, the cause is found and repaired or optimised;
5. where it cannot be optimised, or was not after many attempts, the work
   stops and the decision goes to the owner.

What the results are, so that step 1 can be done (the agent's proposal): on
one recorded input, the same for both, a process in a stream is measured by
the delay and the jitter it adds (the stamp to the publication, at the 50th,
95th and 99th percentile), its share of a core and its resident memory; a
node of the stack also by its replay (K62: the poses within 0.05 m at the
95th percentile) and its tick's time; the orchestration by the wall time of
a flight's start and cleanup and by its script tests. "No worse" is read
against what the old code shows between two runs of itself. What this item
already asks stands beside it: node by node, the replay before any flight,
A14's flights for a node that flies, the CUDA kernels as they are; the first
rewrite pays for the toolchain (the spike named above is its first step, and
for the relays step 1 is item 52's measurement of their jitter).

Decided by the owner on 2026-12-06, on the agent's reservations: the
numerical core (the memory, the grid, the field, the planner) stands in no
echelon for now, since another order of floating-point operations is another
flight and every acceptance flown again; whether and how it is rewritten is
decided after the first two echelons. Of the mission layer the first echelon
holds the two processes alone; a layer in two languages inside one node was
the audit's own warning. Still the agent's proposal and not decided: each
rewrite names its gain before step 1 (for the relays the jitter; for a node
that works, none is known yet but one language).

**The spike and the first rewrite, done on 2026-12-07** (the commits
`957c18b5` to `89ce1e0d`; specification A16). Shipped in [v0.10.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.10.0) on 2026-12-19. The toolchain is a layer over the dev image
(`docker/Dockerfile.rust`, `drone-gazebo-dev-rust:latest`: Rust 1.100.1 by
rustup with clippy and rustfmt, `cargo-ament-build`, `colcon-cargo`,
`colcon-ros-cargo` and the generator `rosidl_rust`, each at a pinned
version), so the dev image's layers stand and no flight's base moved: 0.68 GB
over 9.12 GB, built in 5 min 40 s, most of it `px4_msgs` generated aside.
The generator gave Rust code for 235 messages of `px4_msgs` of 235 and for
the package's 25 of 25; none was refused. The dev image already carried a
packaged Rust generator (0.4.11) whose code rclrs 0.8 does not read, so the
layer's generator is put where CMake finds it first (a build directory
configured before the layer keeps the old one's path: `--cmake-args
-Urosidl_generator_rs_DIR` once). A probe node in rclrs 0.8 read the
autopilot's status and the package's health message from the gate's bag and
published at 10.000 Hz.

The three relays are the package `drone_fault_relays` (three binaries with
the Python relays' arguments and files; 19 tests; `Cargo.lock` under git,
every crate under MIT, Apache-2.0 or a licence as permissive). CPython's
random generator is ported, so a seed gives the schedule it gave: on one
input the schedules and the records of the old and the new relays are the
same byte for byte (ten files of ten). The frame relay stands on Gazebo
Transport's C layer (`gz-transport-sys` of eduidl/gz-rs, Apache-2.0) and
passes a frame as the bytes it came in, writing its header alone again.

The owner's order by its numbers (`tools/relay_jitter.py`; one recorded
input, the streams of r4867, two runs of each code; "no worse" is the worse
of the old code's two runs plus the difference between them):

| Relay, as flown | Python, two runs | Rust, two runs | The bound |
|---|---|---|---|
| IMU (250 Hz): the delay at p50 / p99, ms | 0.222, 0.225 / 0.739, 0.747 | 0.085, 0.087 / 0.51, 0.52 | 0.228 / 0.755 |
| IMU: share of a core; memory | 12.1, 12.2 %; 155, 156 MB | 2.2 %; 101 MB | 12.3 %; 157 MB |
| IMU at four times the rate (1000 Hz): p50 / p99, ms; core | 0.136, 0.145 / 0.40, 0.43; 37 % | 0.031 / 0.075; 3.6, 3.7 % | 0.154 / 0.46; 38.5 % |
| Satellite fixes: the delay at p50, ms; core; memory | 0.33, 0.32; 1.4 %; 157 MB | 0.11; 0.3 %; 102 MB | 0.339; 1.4 %; 157 MB |
| Frames (1280 by 960, 7.5 Hz a side): p50 / p95 / p99, ms | 13.0, 13.2 / 15.2, 15.3 / 15.7 | 11.9, 11.5 / 14.8, 14.7 / 15.2, 15.1 | 13.33 / 15.40 / 15.70 |
| Frames: share of a core; memory | 9.1, 9.3 %; 55, 59 MB | 7.5 %; 43 MB | 9.5 %; 63 MB |

Every one of the 63 cells of the three cases (as flown, the faults by
schedule, four times the rate) is no worse, and nothing is lost or
reordered beyond the schedule's. Step 4 was needed for the frame relay
alone, three attempts: the wrapper's typed path decodes and encodes a frame
(worse than Python in three cells of twenty-one); the C library's allocator
gave a frame-sized buffer back to the system and mapped it again at every
frame (44 percent of a core against 25 at four times the rate; its
thresholds are raised with `mallopt`); the copies, removed by passing the
bytes. In flight the IMU relay takes 0.025 of a core and 107 MB where the
Python relay took 0.144 to 0.161 and 161 MB, the frame relay 0.060 and 33 MB
for 0.073 to 0.190 and 56 to 60 MB (r4909 to r4921 against r4877 to r4886).

Flown on `89ce1e0d` on 2026-12-07 (A14; the container's default image is
the layer's from that commit): the open sky with the signal lost for 90 s
(r4911: three goals of three inside two sigma plus 2 m, 3.68, 1.48 and 1.05
m; the relay's record `lost` from 30.0 to 119.0 s, row for row the Python
relay's of r4869) and Urban five and five, ten counted of ten, no contact
and no failed check: the stereo set 1.344 m/s (r4912 to r4916; 1.335 before),
the lidar 2.212 (r4917 to r4921; 2.448 before, inside the 2.170 to 2.450 of
the twelve series before it, `tools/series_means.py`; the register's
attempts to return to the target). GitHub's run of that commit is green in
both jobs, 31 and 24 minutes against 28 to 34 and 15 to 23 in the two runs
before the layer.

What the toolchain costs is the register's row. What the rewrite showed
that the plan did not name: a rewrite that keeps a seeded behaviour ports
the old language's random generator, or the seed means something else; and
the gain, named before step 1 only as "the jitter", is a seventh of the IMU
relay's core and two thirds of its memory, which no flight can feel: the
relays are the simulator's. **The spike's answer on the supervisor's
language: Rust** (the generation works, the build gains 0.68 GB and under a
minute of gate, and the first rewrite is no worse in any cell).

## 57. An Open Benchmark: The Worlds And The Acceptance For Any Stack

**Type:** contribution, general; proposed in the owner's discussion of
2026-11-22. In the review of the analogs ([related_work.md](related_work.md),
by their READMEs) no open stack was found that publishes a statistical
acceptance in Gazebo; this project has one, and it can serve stacks other
than its own.

**Hard prerequisites:** item 33 (the held-out worlds); item 46 for the
runner's own tests. **Validation prerequisite:** one stack other than this
one run through it.

What exists elsewhere (by their abstracts, read on 2026-11-22): AvoidBench
(TU Delft, 2023; Unity pictures over RotorS dynamics) and FlightBench
(Tsinghua, 2024) score a planner that avoids obstacles; the worlds flown
here are those of DARPA's SubT Virtual Competition, whose own scoring ended
with it in 2021. What none of them is: a whole stack on its own estimate,
with no GNSS, on ROS 2 with PX4 SITL in Gazebo Harmonic, judged in truth.
Both were read in full on 2026-12-07 (stage 0 below;
[related_work.md](related_work.md), "The Benchmarks Of Avoidance"): both
give the stack under test the vehicle's true pose.

What exists here today and judges only this stack, wired through its own
launch:

- **The worlds:** Urban Circuit Practice 01, the cave circuit, the finals
  world and the open sky, each with its truth grid.
- **The conditions:** darkness with the carried light, smoke (A13), the real
  vehicle's imperfections (K52) and the satellite signal lost.
- **The checks, judged in truth:** no contact (R1), the goal within 2.0 m
  (R2), the mean speed (R3, R8), no entry into dense smoke (R7) and the
  survey's coverage (R9).
- **The series and their tools:** `tools/world_series.sh` and
  `tools/flight_sweep.py`.

The stages:

0. **What may be redistributed, and who could fly it.** The three SubT
   worlds carry their licence inventories already (CC-BY-4.0 and CC0-1.0,
   [environment_candidates.md](environment_candidates.md)); the open sky's
   world is the autopilot's with Fuel's models and is read the same way. A
   world that cannot be redistributed is fetched by the user from its source
   by a script. The other benchmarks are read, and a first stack other than
   this one is looked for.
   **Done on 2026-12-07** (below). Shipped in [v0.10.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.10.0) on 2026-12-19.
1. **The interface.** The harness owns Gazebo, PX4 SITL, the sensors, the
   truth and the check. The stack under test receives the sensors' topics
   (ROS 2, each type named) and a goal, commands PX4 over uXRCE-DDS or
   MAVLink, and reports its result. A stack that speaks PX4 offboard should
   need nothing but a launch file of its own.
2. **The tasks.** Fixed starts and goals per world, the seeds and the
   conditions, in levels: a known map; GNSS; no GNSS; darkness; smoke.
3. **The score per task:** the rate of success (no contact and the goal
   reached), the mean speed, the distance from the truth at the goal, and the
   compute used (cores, the GPU), with the host named and the real-time
   factor recorded (A7).
4. **The baseline:** this stack's results on a release's commit.
5. **Published:** `docs/benchmark.md`, the table of results, and the way to
   send one (a pull request carrying the runs' records).

### Measurement And Completion

A stack other than this one is flown by the runner through at least one
world, and its table stands beside the baseline. Until then the item is a
reproducible acceptance of this stack, which is worth publishing by itself.

The risk is that first stack. No candidate flies the worlds as it is
(stage 0's table below, 2026-12-07). What changed since this item was
written: aerial-autonomy-stack is on Jazzy and Gazebo Harmonic and builds
five estimators, though it still plans through no obstacle; the MRS UAV
System's core is on Jazzy, with its Gazebo sensors not yet ported; Agipix
documents Humble and Isaac Sim as before. Three small stacks fly a planner
in Gazebo Harmonic with PX4 over uXRCE-DDS on the autopilot's own position,
so the first foreign flight is most likely a planner given a position, and
the first foreign whole stack MRS's.

To be decided by the owner: whether the benchmark lives in this repository
or in one of its own. What stage 0 adds to that question is the size alone:
the six released bundles are 756 MB, the four models the preparation
downloads from Fuel 462 MB more (Urban Platform 205, baylands 151, Tunnel
Tile 1 104, Coast Water 2), and nothing has to be withheld.

### Stage 0, Done On 2026-12-07

**What may be redistributed.** Everything: Urban, the cave, the finals
world and the open sky load 33, 44, 82 and 2 Fuel models, every one under
CC-BY-4.0 or CC0-1.0, none at a version other than the recorded one and none
recorded nowhere; the vehicle's airframe and the open sky's world file are
PX4's, BSD-3-Clause; the rest is the repository's, MIT
([environment_candidates.md](environment_candidates.md), "What Each World
Loads, And Under Which Licence"; `tools/world_licences.py`). Four models are
in no bundle and are downloaded from Fuel by the preparation; their
licences were recorded nowhere and now are
(`environments/licenses/visual_dependencies.json`). No script that fetches a
withheld model is needed.

**The other benchmarks**, read whole ([related_work.md](related_work.md)).
Proposed for stages 2 and 3, not decided:

1. A world's difficulty beside its name (stage 3): traversability as
   AvoidBench computes it (the mean free path over a grid of points and
   headings, in vehicle diameters) and FlightBench's view occlusion and
   angle over length along the shortest free path, each computed once from
   the truth grid a world already has. A tool and no flight; it lets a
   result here be set beside theirs at a like difficulty.
2. Path optimality and the average goal velocity (stage 3): the flown path
   against the shortest free path of the truth grid, and that shortest path
   over the flight's time, beside R3's mean; notes of the check, not gates.
3. A second track with the true pose given (stage 2): "avoidance alone", in
   which a foreign planner receives the true odometry as in both
   benchmarks, beside the full task in which nothing but the sensors is
   given. It is what lets a planner without an estimator fly these worlds
   at all, and its results are comparable with the two benchmarks'; the
   full task stays this project's own. The track is named in every result,
   since the acceptance forbids the truth to this stack.
4. The processing time reported by the stack under test (stage 1's
   interface): one figure, as AvoidBench asks, which `tools/node_budget.py`
   reads for this stack from its own logs.
5. Not taken: the success rate as the score (R1 stays a condition), a
   generated field of cylinders or trees (the worlds here are places; item
   33's held-out worlds answer overfitting), and any code of FlightBench
   (GPL-3.0) or of its planners.

**A first stack other than this one**, by each repository's README and
top-level tree, read on 2026-12-07; nothing was built or run. Weighed
against the harness's side: ROS 2 Jazzy, Gazebo Harmonic, PX4 v1.17 SITL
over uXRCE-DDS, the sensors as ROS 2 topics, a goal, no GNSS and no true
pose. Searched with GitHub's repository search, the first twelve by stars
of each of: `px4 ros2 autonomy`, `px4 ros2 planner`, `px4 ros2
exploration`, `px4 ros2 obstacle avoidance`, `uav autonomy ros2`, `px4 ros2
vio navigation`, `ego-planner ros2`, `topic:px4 topic:ros2
topic:autonomous-navigation`, `px4 jazzy harmonic`, `agipix`.

| Candidate | ROS 2 | Simulator | To the autopilot | Sensors it expects | Plans through obstacles | Its own position without GNSS | Licence | Last push | Verdict |
|---|---|---|---|---|---|---|---|---|---|
| aerial-autonomy-stack (`JacopoPan/aerial-autonomy-stack`) | Jazzy (Ubuntu 24.04; its README's list of versions) | Gazebo Harmonic, its own worlds (one from SubT's `simple_cave_02`) | PX4 offboard over uXRCE-DDS and px4-ros2-interface-lib modes; ArduPilot by MAVROS; Betaflight by MSP | a camera (YOLO), a 3D lidar, an IMU | no: missions are behaviour trees of waypoints, orbits and offboard controllers; no map and no planner in its packages (`autopilot_interface`, `mission`, `offboard_control`, `yolo_py`, ...) | yes, as an option of the build: KISS-ICP, OpenVINS, FAST-LIO, SuperOdom, MIMOSA | MIT | 2026-12-05 | does not fly it: the right versions and estimators, nothing that avoids a wall. The roadmap's "on Humble" is out of date |
| Agipix, AgiAUTO (`SasaKuruppuarachchi/agipix_autonomy`, branch `dds`; the CERLAB stack ported to ROS 2) | Humble by the platform's setup guide; the README names no distribution | Isaac Sim (the platform's guide); no Gazebo | PX4 v1.16.1 over uXRCE-DDS with px4-ros2-interface-lib 1.16 | depth, a point cloud, RGB, a lidar; PX4's state | yes: an occupancy and dynamic map, RRT/RRT\* and exploration (DEP), B-spline trajectories; navigation, inspection and exploration missions marked validated | a `localisaion` package in the tree, not described | none on the autonomy repository (the platform's is GPL-3.0, its simulation package BSD-3) | 2026-10-02 | an adapter and a port: Humble to Jazzy, Isaac Sim's topics to the harness's, PX4 1.16 messages to 1.17; no licence means it can be run but nothing of it redistributed |
| MRS UAV System (`ctu-mrs/mrs_uav_system`, default branch `ros2`) | Jazzy, as apt packages (`ros-jazzy-mrs-uav-system-full`) and a Docker image for amd64 and arm64 | its own multirotor simulator, FlightForge, and Gazebo (the package's README: "under development due to ROS2 transition", only the default Pixhawk sensors and a rangefinder ported; the lidar and RealSense sessions commented out) | a PX4 plugin of its hardware API (`mrs_uav_px4_api`; its README is marked outdated and does not say MAVROS or uXRCE-DDS) | by the module: OpenVINS (camera, IMU) and Point-LIO (lidar, IMU) cores are ported | yes, as an optional module: Octomap mapping and planning (GPL-2.0 for that module; its README marked outdated) | yes: OpenVINS and Point-LIO cores; ALOAM, LIO-SAM and Hector "TODO (?, probably not)" | BSD-3-Clause (the core) | 2026-12-04 | the nearest whole stack: an adapter for the sensors' topics and the goal, and its PX4 plugin against PX4 1.17. The transition the roadmap waited for has been made for the core; its Gazebo side is the part not finished |
| Aerostack2 (`aerostack2/aerostack2`) | Humble (binaries), Humble and Jazzy from source and Docker | Gazebo (its own assets), others by platform | a Pixhawk platform package (uXRCE-DDS) among its `as2_aerial_platforms` | whatever its state estimator plugin is given (`as2_state_estimator`) | a framework: behaviours and a map server; a planner is a behaviour one adds | plugins, none of its own named in the README | BSD-3-Clause | 2026-12-02 | a framework, not a stack that flies a cave: someone would have to assemble an estimator and a planner in it first |
| AirStack (`castacks/AirStack`) | Jazzy (`robot/`) | Isaac Sim (Pegasus) and AirSim (legacy); no Gazebo | PX4 (its CI waits for "PX4 EKF armable"); the interface layer not described in the README | per stack; layered local and global planners and world models are part of the architecture | yes, by its layers (local planners: "trajectory generation and obstacle avoidance") | a perception layer ("state estimation") | BSD-3-Clause-Clear | 2026-12-07 | an adapter for the simulator: its sensors come from Isaac Sim; needs an RTX 3070 at least by its README. A second simulator beside Gazebo is not this item's harness |
| px4-ros2-ego-planner-navigation (`N1up666/...`) | Humble with CycloneDDS | Gazebo Harmonic, PX4's X500, its own worlds | uXRCE-DDS and `px4_msgs`, offboard setpoints through its own bridge | two depth cameras (forward and upward); PX4's odometry | yes: EGO-Planner (the ROS 2 branch of EGO-Planner-Swarm, GPL-3.0) on a local occupancy map with a memory of obstacles; one flight of 77 m at 1.6 m/s at most in its results | no: it flies on PX4's own odometry | Apache-2.0 (its own bridge and scripts; the planner is fetched) | 2026-08-15 | flies with an adapter in the "GNSS" level only: a depth image from the stereo pair (or a depth camera on the model), Humble to Jazzy, and a goal. The cheapest first flight of a foreign planner in these worlds |
| Ego-Planner-System (`Kinang2/...`) | Jazzy (Ubuntu 24.04) | Gazebo Harmonic, PX4's `x500_depth` | MAVROS for modes and arming, uXRCE-DDS for the topics | a depth camera | yes: EGO-Swarm's planner | no | none | 2026-05-24 | as the row above on the right distribution, with two links to the autopilot (MAVROS beside uXRCE-DDS) and no licence |
| GarudaNEX (`princepatel51204-dot/GarudaNEX`) | Jazzy | Gazebo Harmonic, PX4 SITL, its own facility of 60 by 40 m | uXRCE-DDS; Nav2's `cmd_vel` turned into offboard | a 16-ring 3D lidar | in the plane: slam_toolbox on a slice of the cloud, Nav2 (NavFn and MPPI), an octree beside it; an exploration by information gain, 58 of 78 goals reached in its one run | its odometry is PX4's, bridged; "GPS-denied" is the facility's description | MIT | 2026-08-07 | the right versions and a lidar; flies one level at a fixed height, so Urban's two storeys and a cave's slopes are outside it. An adapter (the lidar's topic, a goal to `NavigateToPose`) would fly it on a flat part of a world |
| Nav3D (`saviodp7/nav3d`) | Jazzy (Ubuntu 24.04) | Gazebo Harmonic, an X500 with a depth camera | PX4 SITL v1.16.2 over uXRCE-DDS, `TrajectorySetpoint` | a depth point cloud; PX4's odometry | yes, in 3D: an OctoMap planning scene and a MoveIt global planner, a behaviour tree that replans when the path ahead is invalid | no | Apache-2.0 | 2026-11-18 | flies with an adapter in the "GNSS" level: a point cloud from the pair or the lidar, a goal as its action, PX4 1.16 to 1.17 messages. A master's thesis's stack: its speed and its behaviour in a long world are unknown |
| swarm-autonomy (`Manas-arumalla/swarm-autonomy`) | Jazzy | Gazebo Harmonic, PX4 SITL, a city world | uXRCE-DDS; a bridge from the VIO to EKF2 with GNSS off | a stereo camera and an IMU, a downward camera | yes: an occupancy grid and distance field with an A\* and an elastic-band optimiser after EGO-Planner's formulation | yes: OpenVINS (vendored), 0.26 m mean error by its README | MIT | 2026-07-02 | the only one found with its own estimate, a planner and these versions at once; its README separates what is validated in PX4 SITL from what runs only in its headless simulator, and the task is a pursuit, not a goal. An adapter (the pair's topics, a goal) and a reading of its "implementation status" before anything else |
| ros2-drone-sar-autonomy (`HARSHAVARDHAN-SEKAR/...`) | Humble | Gazebo Harmonic, PX4's `x500_depth` | MAVROS (position setpoints) | a depth camera, RGB | in the plane: a frontier explorer on OctoMap's projected map | no | MIT | 2026-10-19 | MAVROS and Humble, an exploration in a plane: an adapter and a port for less than the rows above give |
| uosm_uav_stack (`limshoonkit/uosm_uav_stack`) | Humble (Jetpack 6.2) | PX4 SITL with Gazebo, its own virtual maps | PX4 offboard | a ZED Mini stereo camera and a 2D lidar | yes: EGO-Planner with preset or clicked waypoints | on hardware, the camera's; in the simulation not said | GPL-3.0 | 2026-03-18 | a stack built round its own vehicle's sensors (a 2D lidar): not without a port |
| uav-mission-stack (`Lumin-edu/XeroLab-UAV`) | Humble | none in the repository ("Simulation packages are not included") | PX4 1.14 over uXRCE-DDS (branch `main`) or MAVROS | a Livox MID-360 | yes: EGO-Planner | yes: Point-LIO or FAST-LIO into EKF2 | none | 2026-10-20 | hardware bring-up for one lidar; no simulation side to adapt |

**In one line: no candidate flies it as it is.** Three fly with an adapter
and nothing rewritten, where the autopilot has its own position and the
stack is a planner (px4-ros2-ego-planner-navigation, Nav3D, GarudaNEX in a
plane); two would bring their own estimate (the MRS UAV System and
swarm-autonomy), each with an adapter and an unfinished side of its own.

## 58. A Technical Report

**Type:** documentation and credibility; proposed in the owner's discussion
of 2026-11-22. Every close analog in [related_work.md](related_work.md)
stands on reviewed publications; this project has none ("Where It Lags"),
and what it has that the others, by their READMEs, do not (the MPPI on the
GPU in a flying stack, the persistent D\* Lite on a 3D lattice, the
acceptance by series judged in truth) is not written down anywhere a reader
of the field looks.

**Hard prerequisites:** a release whose records the tables are made from.

What it says:

- **The architecture,** on one page: the estimators, the memory, the
  distance field, the persistent planner, the MPPI and the supervisor.
- **The invariants** the navigation stands on: the few rules of the
  specification that carry most of it.
- **The acceptance as a method:** a series per commit, judged in truth, the
  replay (K62), and the count of flights behind the behaviour.
- **The results:** Urban on both sets, the held-out worlds, the open sky's
  10 m/s, darkness, smoke and the survey's coverage, each table made from the
  release's records.
- **What is not shown,** named as plainly as the release notes name it: the
  simulator only, the x500 model's aerodynamics (the rotor drag alone,
  nothing near walls and the ceiling), the sensors' models.

Where it goes: first arXiv (cs.RO), where a first-time submitter needs an
endorsement in the category (arXiv's rule, read again when submitting).
Then, as the owner chooses, the Journal of Open Source Software (a short
paper about the software, reviewed openly on GitHub) or a workshop paper at
ICRA or IROS (their dates read when one is chosen). Each venue's scope, and
its rule on text and code made with an AI agent, is read before a line is
written for it: this repository is written with one, and says so.

The rules: every figure is produced from a record by a script under git (the
rule of [tools/README.md](../tools/README.md)); the text is in English; the
author is the owner; the agent prepares it and the owner submits it.

### Measurement And Completion

The report's source sits under `docs/report/` with the scripts that make its
tables, every number reproducible by a command in the repository. The
submission is the owner's.

**The owner's decision of 2026-12-31.** No endorser is at hand, and since
2026-01-21 arXiv asks an endorsement of everyone who submits to a section
for the first time, an institution's address no longer standing for one
(arXiv's blog and accounts of it; its help pages are read again when
submitting). The report therefore goes first, as a PDF, to Zenodo or to
TechRxiv: on Zenodo as a record of its own, a report, and not as a version
of the software's record, whose DOI names its newest version (item 62, the
data release). arXiv stays for the day an endorser is found, and JOSS comes
later, as written above. Read the same day of arXiv's rule on a text made
with a model (the statement of its computer science chair of May 2026, by
accounts of it): every author answers for the whole text, and clear signs
of a model's output left unchecked bring a year's ban; so the owner reads
the report whole and opens every reference before it leaves, wherever it
goes. Zenodo's and TechRxiv's own rules are not read yet.

Still the owner's to decide: which of the two, and a venue after it.

## 59. The Ground Station

**Type:** new capability, general; proposed in the owner's discussion of
2026-11-22. Items 47 and 56 both name a ground station; this item gives it a
number of its own. The language and the toolkit are the owner's choice: Rust
with egui was proposed, and item 56's order puts the new processes first.

**Hard prerequisites:** item 44's flight supervisor. The station commands
the supervisor and never the planner directly. **Validation prerequisite:**
the channel model of item 15 or item 48, for a link that loses packets.

QGroundControl stays the pilot's station: the arming, the mode (the external
PX4 mode of item 44 is switched there) and the autopilot's parameters. This
station is the mission's.

What the station shows:

- the vehicle's state and health: the estimate and its uncertainty, the
  battery, the autopilot's mode and the supervisor's state;
- the map: the memory's occupied cells, decimated to what the link carries;
- the route and the goal, and the survey's progress (item 34);
- the camera's picture at a low rate;
- the mission's events (K26).

What it sends: a new goal, a stop (a hover), a landing, a return home and the
survey's volume. It never sends an arming or a mode (K29: the pilot arms the
vehicle and chooses its mode).

The link: the commands and the state go to the supervisor (MAVLink was
proposed, so that they pass where the telemetry radio passes; decided in
stage 0); the map and the picture go over a channel that may drop packets
(Zenoh was proposed for item 48). The loss of the station is handled by item
44's lost-link law on the vehicle, not by the station.

The stages:

0. **The interface:** the supervisor's command and state messages.
   **Done on 2026-12-07** ([supervisor_interface.md](supervisor_interface.md),
   `d9d4e257`, built in `785a926b`). Shipped in [v0.10.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.10.0) on 2026-12-19.
   MAVLink 2 through the autopilot, the common set alone and no dialect: the
   commands as `COMMAND_INT` and `COMMAND_LONG` to the supervisor's
   component, the state as the autopilot's own streams and the supervisor's
   heartbeat and `STATUSTEXT`. Flown by a scripted operator on the station's
   link (`scripts/mavlink_station.py`): a goal changed in flight, a stop at
   speed, a return home and the station killed in flight, on both sensor
   sets (item 44's record: r4957, r4958, r4962, r4963).
1. **A station in the simulator:** the telemetry and the commands.
2. **The map and the survey's progress.**
3. **The picture.**
4. **The link model:** loss, delay and bandwidth, and what the vehicle does
   at each.

### Measurement And Completion

In the simulator, a scripted operator works through the station's own
interface: a goal changed in flight, a stop at speed, a return home, and the
station killed mid-flight (the vehicle following item 44's law), under the
channel model. The Urban series flies unchanged with the station attached.

## 60. A Second Platform: The Same Core On The Ground (optional)

**Type:** generality, and a cheap way to real hardware; proposed in the
owner's discussion of 2026-11-22, for the owner's decision whether it is
taken at all. Not before items 44, 46 and 49.

The estimators, the memory, the distance field and the planner do not
depend on the kind of vehicle, and the MPPI comes from ground vehicles. The
item: a ground platform behind the same "vehicle to stack" interface that
item 48 needs. In Gazebo first, a wheeled model on Urban's floors; then a
small real platform with a stereo camera and an IMU, where an error breaks
nothing and no flight permission is asked for.

What changes, which is more than the dynamics (the agent's reading of
2026-11-22, none of it measured):

- the rollouts' dynamics per vehicle, and the base's interface in place of
  the multicopter's offboard (PX4's rover support, or the platform's own
  velocity command; to be read);
- a route held to the ground, and what the drone has no need of: a floor
  that carries the vehicle. Unknown space is traversable for a vehicle that
  flies (the invariant); for wheels a floor not yet seen, a stair and a
  hole are not, so a support layer over the memory is new work. For the
  lidar set a candidate is GSeg3D (DFKI, BSD-3;
  [related_work.md](related_work.md)), which splits a scan into ground and
  the rest on the processor in about 48 ms by its authors' figure;
- the estimator: a visual-inertial estimate on a vehicle that moves in a
  plane at a steady speed observes its scale and its biases poorly (a known
  result of the field, to be read in its papers before the stage), so the
  wheels' odometry is one more input.

A legged platform takes the same velocity command, but its vendor's gait is
commonly a learned policy in the control loop, which the rule of item 50 is
read against before one is chosen.

What it is not: a second project. The drone stays the product. Other kinds
of robot were weighed in the same discussion and left: arms are another
field with its own planners; a humanoid's walking is a learned policy; a
boat nearly always has GNSS, which is not this stack's ground; under water
the cameras and the lidar this stack reads give way to sonar. The cheaper
first step to real sensors is item 51's rig carried by hand.

### Measurement And Completion

Urban's floors are driven point to point under the same acceptance (R1, R2,
the speed measured rather than set), and the drone's series is unchanged.

To be decided by the owner: whether the item is taken, wheeled or legged,
and when.

## 61. Exported Libraries: The Planner And The Geometry For Other Stacks

**Type:** contribution and architecture; proposed in the owner's discussion
of 2026-11-24, recorded on 2026-11-28. Not in 1.0.

Parts of the stack are of use without it and already free of ROS (the
discussion's count on `34bdb26`, not measured again here): the persistent
D\* Lite on a 3D lattice (about 8.2 thousand lines, on the standard library
and some ten of the project's headers), the occupancy grid and the distance
field (about 4 thousand), the MPPI engines (about 8.9 thousand, bound to the
stack's contracts: the route's projection and handover, the finite horizon,
the ability to stop, the cost written into the CUDA kernel). The condition is
reuse: the stack depends on what is exported and never carries a copy.

- **The way chosen by the owner: packages of plain CMake inside this
  repository**, without ament and without ROS (`install(EXPORT)`,
  `find_package`). `drone_city_nav` depends on them as on any package: one
  source of truth, a library and the stack changed in one commit, the gates
  and the series as before. Another project builds the one package it needs.
  A read-only mirror made by `git subtree split` at a release can be added
  later without rework, if a library needs a face of its own; a repository
  of its own as the source of truth is not taken (every change two pull
  requests and a pinned version, A14's series flown for a change elsewhere).
- **First** the D\* Lite with the geometric core beneath it (the grid and
  the distance field, of use alone as a distance-field library without ROS):
  the cleanest border, and the review of the analogs found no open
  incremental 3D D\* Lite for a flying vehicle.
- **Second** the MPPI on the GPU, cut so that the kernel depends on the
  distance field and the route and not on the stack's contracts (in: the
  field, a reference route with its speeds, the state, the vehicle's limits;
  out: a horizon of controls). The acceptance of a separation, the handover,
  the arbitration and the execution's checks stay in the stack. A cost that
  is wholly pluggable is not proposed: it is a rework of the kernels.
- **Not exported:** the obstacle memory (it stands on I1 and I3 and on ROS),
  the safety laws, the estimators (OpenVINS exists), the stereo (a wrapper
  of OpenCV).
- **What it costs:** interfaces the agents may no longer change freely
  (semantic versions, a changelog of their own), the unit tests moved with
  each library, neutral names, users' questions.

**The demand, read on 2026-12-20** ([related_work.md](related_work.md),
"Open Problems Read On 2026-12-20", the first of five). PX4's own obstacle
avoidance is withdrawn ("no longer supported or maintained, and should not
be used in any PX4 version"), its forum knows "no open source project by
the PX4 team that supports ROS 2 and is maintained", and its guide points
at external modes written on ROS 2, which this stack already is (K91). What
a vehicle's owner would take is therefore not a library but the mode: a
package, and a guide from a PX4 vehicle with a depth camera or a lidar to a
flight to a point, measured (the time to install, the flights, no contact,
the speed and the clearance, on a CPU and on a GPU). Proposed as a face of
this item beside the libraries, with item 27's blocks for what a real
vehicle asks; not begun.

**Stage 0:** the cut measured: which headers leave with the planner, and
what of the stack has to be untied from them.

**The goal is written** (2026-12-31, on the owner's statement; not begun).
Its stages: the cut measured, with a table here; the geometry and the D\*
Lite moved, proven by the routes on recorded updates of the map being the
same bit for bit before and after, and the search no slower than its
measured spread; the MPPI moved the same way, or not moved with the reason
and the figures written here, which is an allowed end of that stage; each
library built by a stranger's hands (a clean `ubuntu:24.04` with no ROS, a
fresh clone, an example through `find_package`, its unit tests) and by a
job of CI; a README a library with an example of thirty lines, a picture
made by a script, measured figures and its own version. Read for the
goal's facts on `a15f8f8e`: the planner is 20 files and 8846 lines with 10
headers of the project beside it and none of ROS, OpenCV or Eigen; the
files with "mppi" in their names take 105 other headers of the project.
The mode for a vehicle of one's own, which the paragraph above proposed as
a face of this item, is item 66. How a library is shown, first the picture
and then the code: [related_work.md](related_work.md), "Read On
2026-12-31".

## 62. Being Found: Catalogues, A Citation, A Documentation Site

**Type:** engineering, an independent recurring workstream; the owner's
discussions of 2026-11-24, recorded on 2026-11-28.

People reach the repository through GitHub itself (its trends, its topics);
on the web nearly nothing describes it in words, and words are what search
engines and the assistants that search read. The steps are done once and
then work by themselves.

**Done on 2026-11-28**, shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0). `CITATION.cff` (GitHub's "Cite this repository"; its
version is one of the places `tools/release_check.sh` reads).
`.devin/wiki.json`: the pages and notes DeepWiki builds its wiki from. The
wiki it had planned by itself was fresh and well ordered but described
structures: one invariant of eight named, the MPPI's fields without its 8192
rollouts or its 20 ms tick, the memory's hit counters without "unknown space
is free"; the file states the invariants, the requirements, the figures,
"simulation only" and whose decisions are whose, and lists twenty-five pages
after the guide's order. The "Ask DeepWiki" badge and the invariants I1 to I6
in the README, which every other generator and crawler reads too.
`tools/github_traffic.sh` keeps the views, the clones and the referrers,
which GitHub holds for 14 days (the first sample: 336 views by 161 visitors
and 1316 clones by 225 in 14 days; the referrers after GitHub itself are
Google, LinkedIn, Reddit and the ROS Discourse post).

**Left, by return on effort:**

1. A row in the ROS Aerial working group's list of aerial autonomy stacks
   (`ROS-Aerial/aerial_robotic_landscape`, `docs/aerial_autonomy_stacks.md`;
   the row's facts are in [related_work.md](related_work.md)) and one in a
   curated list or two that fit. A pull request to another project is the
   owner's to send. **Sent on 2026-12-23** at the owner's word: one row in
   the list's table of indoor navigation packages,
   [pull request 189](https://github.com/ROS-Aerial/aerial_robotic_landscape/pull/189);
   whether it is taken is its maintainers'.
2. ~~Zenodo linked to the repository: a DOI a release, picked up by the
   academic indexes.~~ **Done on 2026-12-19** (the owner's account): every
   release from v0.10.0 on is archived there as a version under one DOI,
   [10.5281/zenodo.25420960](https://doi.org/10.5281/zenodo.25420960);
   `CITATION.cff` carries it and the README its badge.
3. A documentation site on GitHub Pages built from `docs/`, the repository's
   homepage set to it, with a sitemap, an `llms.txt` and the comparison of
   [related_work.md](related_work.md) as a page. **Built on 2026-12-18**
   (`tools/docs_site.py`, `.github/workflows/pages.yml`): the site is a
   rendering of `main` by GitHub's own Jekyll, the README its front page,
   every page of `docs/` a page of it, the links that leave `docs/` led to
   the repository, `llms.txt` generated from the pages' first sentences.
   Shipped in [v0.10.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.10.0) on 2026-12-19.
4. A social preview picture in the repository's settings (every link's
   preview shows it), and a short clip at the head of the README (the clip
   done on 2026-12-18: `docs/media/flight_hall.gif`, twelve seconds of
   r4287 in real time; the preview picture is the owner's, in the
   repository's settings: set on 2026-12-23, 1280 by 640).
5. What other items bring: the technical report (item 58), recordings or
   truth grids on Hugging Face (item 51), a page on ROS Index (rosdistro's
   rule for an entry without a binary release is to be read first).
6. `tools/github_traffic.sh` run with the weekly review of the forks, so
   that a step is read by the referrers it brings.

**Read by the referrers on 2026-12-18** ([forks.md](forks.md)): 219 of 248
visitors in 14 days opened the front page and little else, so the README was
cut to what a visitor decides by (852 lines to 220: what the stack is, the
recording, the measured figures, the quick start, the invariants, the
index), its manual moved into documents of their own. An assistant's answer
(chatgpt.com) brought 9 visitors, as LinkedIn's 10: step 3's site with an
`llms.txt` stands. Zhihu and Baidu brought 4: a short README in Chinese is
proposed, against the repository's rule that its documentation is in
English, so the owner's to decide. The short clip at the README's head (step
4) was added the same day.

**Read on 2026-12-30** (the owner's question: an assistant and a web search,
asked by the essence and not by the name, did not give the project). What
was checked that day:

- A web search in English by the stack's terms ("GNSS-denied", "PX4",
  "ROS 2", "stereo", "MPPI", "Gazebo") gives the README first, then the ROS
  Discourse post and the DeepWiki page (the search tool the agent has; the
  index behind it is not known). The copies it reads are old: a README that
  names v0.5.0, the post of v0.2.1.
- An assistant that does not search answers from its training set, which
  ends months before the answer; the repository is of September 2026. No
  vendor takes a site or a project for training: OpenAI's data-partnership
  form reads "not accepting submissions", and both OpenAI's and Anthropic's
  pages on their crawlers describe opting out alone (a crawler for training,
  one for the search index, one for a user's own request, each its own name
  in `robots.txt`). A project is learned from the public web, and found by
  the search an assistant runs.
- Software Heritage does not hold the repository (its API: origin not
  found). The open code corpora models are trained on are built from that
  archive; its "Save Code Now" form takes a public repository's address.
- Context7, the index coding assistants read documentation from, does not
  hold it either; its form takes a public repository's address.
- The site's `robots.txt` lies at the project's path, where no crawler
  reads it: the host's root answers 404, so everything is allowed, and the
  `Sitemap:` line is never seen. The sitemap (55 pages) reaches an engine
  only when it is submitted: Google's Search Console (a URL-prefix property,
  verified by a tag in the page's head) and Bing's Webmaster Tools, whose
  index ChatGPT's search is reported to draw on (third-party sources;
  OpenAI names no provider).
- Nothing about the project is written in Russian or Chinese, so a query
  in those languages has nothing to find.

**Done on 2026-12-30**, at the owner's word and in the owner's accounts:

- The words a plain query is made of. "Quadcopter", "algorithm" and "open
  source" did not stand in the README once, and a search by them did not
  give the project: its opening now says what the repository is in those
  words, and its keywords carry them. The repository's description on
  GitHub says the same, and the topic `quadcopter` took the place of
  `model-predictive-control` (GitHub allows twenty).
- Software Heritage: the "Save Code Now" request is accepted (request
  2820711).
- Context7: the repository is submitted and claimed for the owner's
  account (`/formiat/px4-ros2-drone-nav`), and its settings are read from
  `context7.json` at the repository's root, which keeps the index to `docs/`
  without the plans, the registers of debt and the reviews of other
  projects, so that an assistant does not give a plan for a built function,
  and states three rules (simulation only, the container scripts, the
  specification as the source of numbers). The first index was of the whole
  repository; a refresh is the owner's alone, and "what agents read" has to
  be switched to the file in the library's settings.
- The site: Google's and Bing's verification files and an IndexNow key
  stand in the site's source. The site is verified in the Search Console (a
  URL-prefix property) and in Bing's Webmaster Tools, `sitemap.xml` is
  submitted in both, and its 55 pages are handed over by IndexNow (answered
  202). GitHub's Actions were degraded that evening: the site's build stood
  in the queue for hours, and the consoles were finished after it.
- The replay records' release is marked a pre-release
  ([release_process.md](release_process.md), step 5).

**Read on 2026-12-31**, a day after. Every page of the site showed the
project's description under its title, and the front page's title was the
project's name with that whole description: each page of `docs/` now
carries a description of its own and the front page's title a tagline
(`tools/docs_site.py`), and Google's verification file is out of the
sitemap, which names 55 pages again. The Search Console knows the front
page ("URL is on Google") and none of the pages of `docs/` it was asked
about ("URL is unknown to Google"); indexing is requested for the front
page and four pages (the overview, the missions, the localization, the
guide's first). Its sitemap still reads "Couldn't fetch" with no reason
given, after a second submission too; the file itself answers 200 as
`application/xml` to Google's crawler, is well-formed and names only the
property's pages. Context7's index is of `docs/` alone, without the
excluded documents. Software Heritage's request is still scheduled.

**Google's notice of 2027-01-02** (to the site's owner): its systems began
to collect impressions for the site on 2026-12-31, "pages from your website
are now appearing in Google search results for some queries". The queries
and the pages are in the Search Console's performance report.

**Left of it:** the sitemap's status in the Search Console, to be read with
the weekly review (if it stays "Couldn't fetch" for a week, the cause is to
be looked for, not waited out) and its first reading in Bing's console;
the project's DOI, which
names the data release as the newest version until the next code release or
until Zenodo's support removes that record (the owner's request); a post for
the current release on ROS Discourse, where the old one still answers; an
article in Russian; the technical report (item 58), which is what an
assistant cites.

Never: stars bought or exchanged, automated posting, pull requests to lists
the project does not belong in.

## 63. A Ground That Can Be Told Apart: An Open-Sky World Of Our Own

**Type:** simulation and validation; the owner's proposal of 2026-11-29, after
the probe of a camera looking down (item 39, stage 3). Not in 1.0.

**Hard prerequisites:** none; the environment pipeline of item 11 and the
scenario tool of item 39 stage 0 are in place. **Validation prerequisite:**
`tools/down_recognition.py` and the evaluation camera of the probe.

The open sky's world is the autopilot's baylands park (a Fuel model): its
ground is one grass texture laid as tiles, and from above places a hundred
metres apart are the same picture (17 of 225 pairs of places out of each
other's sight accepted as one, r4348). It was chosen for the speed, the
signal's faults and its trees and buildings, and serves them; it cannot
answer whether a look at the ground brings an estimate home, and it would
teach a recogniser to close loops wrongly.

The proposal: a world generated here, with a seed, whose ground no two
places share. Not realism and not beauty: enough for a place to be told from
every other.

- **What varies:** the ground's picture itself (no period: patches of grass,
  soil, gravel, drawn over the whole extent and not repeated), and things on
  it that have an outline: a road with its kerbs and markings, paths, bushes,
  stones, a few structures. What has height is geometry with collisions and
  enters the truth grid, as every world's obstacles do.
- **How it is accepted, before any estimator reads it:** by the measurement
  that refused the park. On a recorded loop, `tools/down_recognition.py`
  accepts no pair of places out of each other's sight, and recognises a place
  flown twice at one height. The world's own figure, not a flight's.
- **What it does not prove.** How distinct the ground is here is our choice,
  so a recogniser that works on it has shown its mechanism and nothing of
  real ground; that is what a recorded aerial set with a camera looking down
  shows (item 51). An aerial photograph with a licence that allows it,
  draped over the same terrain, is the other candidate for the ground's
  picture and carries the real statistics; stage 0 weighs the two.
- **What the world does not repair.** The probe's second cause is the
  route's: the vehicle came back over its track 9 to 12 m higher or lower
  than it had flown it, a scale of five to ten between the views. That is a
  matter of the mission (the height of a return) or of the matcher, in item
  39.

**Stage 0:** what the renderer carries: a picture without a period over the
route's extent at the resolution a camera 2 to 10 m up needs (a centimetre
or two a pixel under the vehicle is some hundreds of megapixels over a square
kilometre: tiles that differ, a detail layer over a coarse one, or a strip
along the route), its cost in the simulator's real-time factor and the
GPU's memory; the generated picture against an aerial photograph. **Stage
1:** the generator as a tool with a seed, the world as a fixture of the
environment pipeline with its truth grid and a scenario drawn by
`tools/open_sky_scenario.py`. **Stage 2:** the probe flown again on it; then
item 39's stage 3 is decided on a world that can answer.

**Two measurements for this world when it stands** (the owner's word of
2026-12-23):
whether the memory holds open ground under a low flight, and whether the
route's clearance centering lifts a route's inner vertices over flat ground
(a goal 3 m up reached by a hump). If either shows: a floor above the
terrain that a mission may set, and a centering that keeps a vertex's
height where its clearance is set by what lies below it. Measured first;
nothing is built before that.

## 64. Planes As A Second Layer, From What Was Measured

**Type:** localization and missions; the owner's discussion of 2026-11-30 (on
`740b5cdd`), recorded on 2026-12-06. Not in 1.0. Each use is measured before
it is built.

Whether large planes (walls, a floor, a ceiling as polygons) should stand in
the place of the point cloud or the voxels. They should not:

- the cave and the finals world are not flat: the voxels stay, and the planes
  are double work;
- a plane builds a wall between measured points: a prohibition by inference
  and not by measurement (I2), and unknown space that is no longer free (I1);
  a door in a wall not measured through would be closed;
- nothing gets faster: the distance field already answers "how far is the
  nearest obstacle" in constant time;
- two representations have to be kept in step (moving bodies, repeated
  observation).

The cloud is the input alone today: the memory is voxels of 0.25 m with the
distance field over them, and local planes exist already (`point_plane_map_3d`,
cells of 0.4 m, each with a plane through its points, which the scan-to-map
registration of both estimators uses). Planes as a second layer, built only
from what was measured, are of use in narrow roles, by falling return:

1. **The heading from the walls.** Where walls run in two or three
   directions, a histogram of the normals `point_plane_map_3d` already holds
   corrects the heading with no magnetometer, up to a turn of 90 degrees,
   which the estimate resolves. Under a millisecond a keyframe. First the
   measurement: how much heading drift is left on Urban, and what the main
   directions would take off. The agent's amendment to the discussion: the
   open sky is not where it pays (few walls in the pair's 5.2 m, and the
   magnetometer holds the yaw there, K60); it pays inside a building where
   steel disturbs the magnetometer, which the simulator shows only through
   `scripts/magnetometer_disturbance.py`.
2. **A place to land.** A level patch of the vehicle's size near it, asked
   once a second from the voxels round the vehicle: for the failsafe ladder's
   landing where the vehicle stands (K90), which knows a flat floor alone
   (K30; the finals world's round tunnel floor met a leg at every landing),
   and for a landing on a point or a dock (item 47). **Measured on
   2026-12-09 and not built** (specification K109, `tools/landing_patch.py`):
   of 440 landings in 476 kept flights two rested tilted 21 degrees or more,
   both before the repairs that ended them (K105 and the flight supervisor)
   and neither with a level patch in its memory within 2.0 m; the finals
   world's round floors tilt the vehicle 9.4 degrees at the 95th percentile
   and 16.6 at the most, and it stands.
3. **The inspection of an object** (item 47): a wall's plane and its normal
   give the distance and the attitude of a pass at a set distance. **Measured
   and built so on 2026-12-09** (specification K110,
   `tools/inspection_plane.py`): the plane of a `point_plane_map_3d` cell
   gives the wall's normal within 0.5 degrees at the median on the lidar and
   5.4 on the cameras and its distance within 0.11 m, where the distance
   field's gradient points more than 45 degrees off in 15 to 23 percent of
   its answers; the inspection keeps a plane map of its own for the box and
   needs no global map of planes. Since 2026-12-20 (the goal of 2026-12-18,
   part 1; specification F27, K128) the measured normal also tells the face:
   a surface belongs to the face named in the operator's command when its
   normal stands within 45 degrees of the named one, and round a
   free-standing object every face is planned. Shipped in [v0.11.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.11.0) on 2026-12-25.
4. **A compact map for the station and the fleet** (items 59 and 48): a wall
   is a few numbers and not thousands of voxels, on a channel that loses
   packets. A global map of planes kept up to date (merging, updating,
   polygons) is moderate to compute and dear to build: only when the station
   or the fleet asks for it.

Extracting planes from every depth frame costs milliseconds of a core a
frame (an estimate) on the stereo set, where the processor is the bound
already: not proposed.

## 65. The Inventory Of A Warehouse: Labels Read Along The Racks

**Type:** product, a mission of item 47; the owner's discussion and draft of
2026-12-19, entered with its sources opened. Not in 1.0. A proposal:
nothing here is built or measured, and the thresholds below are the owner's
to set.

**Hard prerequisites:** item 47's inspection of an object (F25, K110), whose
passes at a set distance this mission flies along a face instead of round a
box. **Validation prerequisites:** the warehouse world of stage 1; item 59's
interface for the order.

**Why.** Warehouses count their stock by people on lifts; drones that fly the
aisles at night and read the labels are sold today (Corvus Robotics, Verity,
Gather AI), and their competitor is a ground robot with a mast (Dexory, up
to 14 m). The products fly indoors with no satellite signal and no compass;
Corvus's drone keeps a map made at installation and updated every flight,
localises by visual-inertial SLAM over a dense volumetric map and runs its
autonomy on ROS and PX4, all on board
([IEEE Spectrum](https://spectrum.ieee.org/drone-warehouse-corvus-robotics)):
this stack's architecture. Of the missions weighed in the owner's
discussions it is the nearest to the core, it is measurable against a truth,
and it observes no person. How the products do it is in
[related_work.md](related_work.md), "How Products Count A Warehouse's
Stock", read before stage 0.

**The mission.** The order is an aisle's face as a box in the map frame, its
levels, and a distance d (as F25: the code knows no warehouse by name, I5).
The vehicle flies the face level by level at d, its reading camera on the
face, and logs every code it decodes with the camera's pose and the time.
What a warehouse system expects at each location is the station's (item 59),
not the vehicle's: the vehicle reports what it read and where, and the
station compares. An aisle closed for work is an aisle the station does not
order; it is no prohibition in the memory (I2). The mission adds no law of
its own.

**What the stack cannot do today, by its own numbers** (estimates; stage 0
measures them):

- **An aisle's width.** The clearance law at rest is the envelope's 0.82 m,
  and with the estimate's 0.33 m and a voxel a viewpoint stands clear at
  1.40 m from a surface (K110). An aisle flown down its middle with that
  margin is some 2.8 m wide. The products fly narrower ones: Corvus from
  1.27 m, and 1.78 m at GNC's reserve with a vehicle of 1.17 m
  ([DroneXL](https://dronexl.co/2026/06/27/corvus-robotics-drones-gnc-98-day/)).
  The airframe is not what binds (the x500 is smaller than Corvus's
  vehicle); the envelope's margin and the 0.25 m voxel are.
- **The camera.** The stereo set's left camera spreads 120 degrees over 1280
  pixels: at 1.4 m a pixel is some 3.8 mm of the face. A pallet's SSCC is
  carried in a GS1-128 bar code alone, its bars from 0.495 to 0.94 mm wide
  (GS1's guides, read through a search); read at two pixels a bar it needs
  0.25 to 0.5 mm a pixel, a view of 13 to 26 degrees over 1280 pixels at
  1.4 m. A tag of 146 mm (AprilTag 36h11) is read by the camera as it is,
  four or five pixels a cell. The lidar set's thermal camera does not read
  print.
- **Aisles that look alike.** Item 41's closures may close on the
  neighbouring aisle: the racks and the walls stay and look the same while
  the goods change. A tag at each aisle's end, or the location labels a
  warehouse already carries on its beams, gives an absolute fix by a
  program (item 50 is not needed).
- **The speed.** A code is read from a frame held still or a slow pass
  without blur (Corvus flies at a walking pace); R3's speeds bind the legs
  between aisles, not the passes.

**Stage 0** (reading, no mission): (1) the narrowest aisle the stack flies
as it is, on both sensor sets, its least true clearance read by
`tools/body_truth_clearance.py`, and what would narrow it (the envelope's
margin, a finer voxel near the faces, the estimate's error between racks);
(2) the reading camera: the pixels a millimetre a GS1-128 SSCC, a QR code
and a tag need, the camera that gives them (a second camera looking
sideways, or the vehicle's yaw toward the face), its cost in the renderer's
real-time factor; (3) the decoder, a program: ZXing-C++, ZBar, OpenCV's QR
detector, AprilTag 3. Their licences are named from memory (Apache-2.0,
LGPL-2.1, Apache-2.0, BSD-2-Clause) and are read in their repositories
before any is proposed.

**Stage 1** (the world): a warehouse generated with a seed, as item 63's
ground is: rows of racks with levels and beams, pallets, a unique code on
each pallet's face drawn as a texture, a location label on each beam, a tag
at each aisle's end, aisles of three widths; its truth: every label's code
and pose beside the truth grid every world carries; and the warehouse
system's file, what each location holds, with discrepancies planted in it (a
pallet missing, one moved, one whose label differs). The candidates already
weighed (AWS RoboMaker Small Warehouse under MIT, some 18 by 25 by 15 m, and
Industrial-Warehouse) are a check of the loader, not of the mission
([environment_candidates.md](environment_candidates.md)).

**Stage 2** (the mission): the inspection's passes along a face, level by
level; the decoder's node; the codes logged with their poses; the station's
comparison with the file.

### Measurement And Completion

Proposed, for the owner to set (a requirement of the specification, as R11
for the inspection): of the aisle's labels by the truth at least 0.95
decoded, each attributed to its location by the camera's pose (within half a
pallet's width); every planted discrepancy found and none reported where
there is none; no contact, home, landed and disarmed; on each sensor set
whose camera reads the codes; the narrowest aisle flown named. The time per
location is recorded beside the products' figures (Corvus: 200 to 400
positions an hour a drone with its recharges) as context and not as a
requirement.

**Among item 47's missions** (the owner's discussion of 2026-12-19). The
nearest to the core is not the simplest. What the warehouse needs beyond
the mission is a world of its own (the largest part), a reading camera, a
decoder and, for the products' aisles, a narrower clearance than the laws of
K110 give. Of the missions item 47 leaves open (the search by heat, the
following of a target, the relay, the dock), the search by heat is the
simplest by the agent's estimate: the survey's frontiers, the thermal core's
warm body (K64) and the moving layer's bodies (K65, K66) exist, Urban holds
walking bodies, and what is left is a mode of the survey that reports the
bodies it found with their places, accepted by the share of the truth's
bodies found; on the lidar set alone, which carries the thermal camera. It
is also half of the owner's condition for a mission's video (2026-12-18):
the vehicle detects its target itself. The order proposed, by the work
each needs and not measured: the search by heat; this item on wide aisles
(some 3 m) with codes the stereo set's camera reads (large QR codes or
tags); this item on the products' aisles and GS1-128 labels; the following
of a target; the relay, after item 48.

**Not in this item:** the dock and its charging (item 47's shared part);
several vehicles over one warehouse (item 48: the station handing out aisles
is the fleet's central tasking); RFID; counting cases in a picture (item 50);
flight in the dark (item 17's darkness answers part of it).

To be decided by the owner: whether the item is opened, and whether before
or after the search by heat; whether the aisle's width is a goal of its own
(the narrow aisles of the products) or the mission is accepted on wide
aisles first; the reading camera.

## 66. The Stack As A PX4 Mode For A Vehicle Of One's Own

**Type:** product and credibility; the owner's statement of 2026-12-31, on
the demand read on 2026-12-20 ([related_work.md](related_work.md), "Open
Problems Read On 2026-12-20", the first of five; item 61, "The demand").
Planned, the goal written, not begun. Not in 1.0.

PX4 has withdrawn its own obstacle avoidance, its forum knows no maintained
open project for ROS 2, and its guide points at external modes written on
ROS 2. This stack is such a mode (K91), and nobody with a vehicle of their
own can take it: it is tied to the project's model (`x500_lidar_3d`), to
that model's sensors and to the estimators those sensors feed. What a
vehicle's owner would take is the mode with one page of instruction: from a
PX4 vehicle with a depth camera or a 3D lidar to a flight to a point round
the obstacles.

- **What is added, and no more** (the owner's statement): an input for a
  depth image; a localization profile that takes the autopilot's position
  as it is, wherever the autopilot has it from; one file that describes a
  vehicle (its size, its sensors' mounts, their topics, its speed limits).
- **What is not touched:** K29, I1, I2, I5 and the braking contract; the
  speed follows from the sensor's range. The default stays offboard, and
  the stereo set's two goals off through the mode (the register's row on
  K91) are not this item's.
- **Where it is proven.** There is no real vehicle, so in the simulator on
  vehicles that are not the project's: PX4's stock `x500_depth` (a depth
  camera) and, since PX4 v1.17 has no stock model with a 3D lidar (read on
  2026-12-31: `x500_lidar_2d` is one plane, `x500_lidar_front` one beam),
  its stock `x500` with the project's lidar.
- **The risk named first.** One camera with a narrow view does not see
  sideways, up or down, and unknown space is traversable (I1). If that
  brings a contact, no law is softened: the least set of sensors that
  flies is measured and written. "Not with one such camera; this is what
  it takes" is a result.
- **Stages:** the gap measured on a stranger's path, on paper and in a
  clean directory; the gap closed, proven on a record before any flight; a
  ladder through the mode on both vehicles (the takeoff and the mode's
  entry, a point in the open, a point behind an obstacle, Urban); the
  acceptance, five Urban flights on each with the GPU and three on each on
  the CPU engine, with the speed, the clearance and the load written; the
  page, in English, that says first that no real vehicle has flown the
  stack and orders the first checks (no propellers, an empty field, nobody
  near, a pilot with a transmitter and a kill switch); the page executed
  to the letter in a clean directory, the time to the first flight taken
  and every place of guessing repaired; a draft of a post for PX4's forum,
  not sent.
- **Verified versions:** PX4 v1.17 and ROS 2 Jazzy; of any other the page
  says "not verified".

### Measurement And Completion

Done when both vehicles have flown the acceptance through the mode with no
contact and every goal by R2, the page has been executed to the letter with
its time written, and what one camera cannot do is written with its
numbers. A real vehicle is not this item's: item 27's blocks stand.

## Completed

Each entry keeps its original number. The release that shipped it is linked;
the detailed contracts live in the code, its tests, `CHANGELOG.md`, and the
documents named below.

### 1. Interceptor Drone (Completed, Removed)

Shipped before the first tag; see the `v0.1.0` entry in `CHANGELOG.md`. Three
interceptors pursue one attacking drone in isolated PX4 and ROS namespaces,
each from an independent radar-derived target track with predictive guidance
and no terminal goal hold. A separation of 5 m or less destroys the capturing
pair and records the intercept outcome.

Removed from the repository by item 15 stage 0 on 2026-09-17; this entry is history.

### 2. Radar Measurement Simulation (Completed, Removed)

Shipped before the first tag (`v0.1.0` in `CHANGELOG.md`). The interceptor
sees only range, bearing, elevation, and radial velocity from an ideal radar
with a correlated random-walk cadence between 0.1 s and 3.0 s; swept raw-clear
visibility commands 20 Hz track mode. Truth adapters, referees, radar
simulators, trackers, and guidance are separate nodes, and contract tests keep
absolute target position out of the interceptor-facing `RadarScan`.

Removed from the repository by item 15 stage 0 on 2026-09-17; this entry is history.

### 3. Target Motion Prediction (Completed, Removed)

Shipped before the first tag (`v0.1.0` in `CHANGELOG.md`). Guidance solves
the constant-velocity intercept from the latest track, capped at 15 s and at
1 s inside the target corridor, with spatial hysteresis and a smoothed horizon.
The planner clips the prediction at the first raw occupied cell without
inflation or prohibited regions; swept visibility of the target switches to
direct moving-target MPPI pursuit.

Removed from the repository by item 15 stage 0 on 2026-09-17; this entry is history.

### 4. Multiple Interceptors Versus One Attacker (Completed, Removed)

Shipped before the first tag (`v0.1.0` in `CHANGELOG.md`). Three interceptors
from three city corners own independent PX4, navigation, radar, tracker, and
guidance pipelines; optional directional hypotheses converge to zero near the
attacker. The first interceptor within 5 m destroys the pair, survivors enter a
typed stationary hold, and interceptor-to-interceptor proximity is collateral.

Removed from the repository by item 15 stage 0 on 2026-09-17; this entry is history.

### 5. Multiple Interceptors Versus Multiple Attackers (Completed, Removed)

Shipped before the first tag (`v0.1.0` in `CHANGELOG.md`). The generic N x M
launch pipeline runs the 2x2 scenario through the `sim_multi_intercept_*.sh`
wrappers. Each interceptor keeps one radar-derived track per detection, a typed
assignment coordinator minimizes estimated intercept time with hold, threshold,
and confirmation hysteresis, and the referee records one terminal outcome per
attacker. Attackers are not respawned.

Removed from the repository by item 15 stage 0 on 2026-09-17; this entry is history.

### 6. Cooperative Multi-Drone Air Traffic (Completed)

Shipped before the first tag (`v0.1.0` in `CHANGELOG.md`). Four civilian
drones exchange typed bounded-validity flight intents at 20 Hz and select
deterministic complementary vertical or lateral maneuvers from predicted
closest approach. Separation is a strong soft MPPI cost, never a prohibited
grid or inflated obstacle; static passages expose raw-validated lane capacity
with deterministic right-of-way. Static and no-static scenarios passed the
referee.

### 6.1. Non-Cooperative Collision Avoidance In Interception Missions (Completed, Removed)

Shipped before the first tag (`v0.1.0` in `CHANGELOG.md`). Every attacker
carries an anonymous airborne radar and a variable-time tracker; a finite
trajectory cost below 10 m with anticipation to 20 m and a raw-validated
maximin acquisition drive avoidance. Raw occupancy remains stronger than
separation and no exclusion volume exists, so physical interception stays
possible. The 3x1 and 2x2 scenarios passed with and without a static map.

Removed from the repository by item 15 stage 0 on 2026-09-17; this entry is history.

### 7. Advanced 3D Passages (Completed)

Shipped before the first tag (`v0.1.0` in `CHANGELOG.md`). A chunked compiler
turns raw `Occupancy3D` and the matching `ESDF3D` into a map-fingerprint-bound
`FreeSpaceTopology3D` of portal patches and medial passage segments with strong
IDs. Planning resolves `PassageTraversal` objects lazily over the sparse graph
and derives a varying 3D cross-section envelope from raw occupancy; MPPI and
route activation keep final raw swept-footprint validation. Strict artifacts
exist for the compact fixture and the Urban, Cave, and Finals maps.

### 8. 3D Perception And Raw-World Foundation (Completed)

Shipped before the first tag (`v0.1.0` in `CHANGELOG.md`). Organized Gazebo
3D lidar beams are timestamp-aligned, resolved to a full-6DoF acquisition pose,
and ray-integrated into revisioned `unknown/free/occupied` `Occupancy3D` with
dirty-chunk transport and chunked immutable snapshots. Only confirmed
`Occupied` is a hard prohibition; relabeling `Free` and `Unknown` changes
nothing. No-static production navigation uses the 3D lidar profile; there is no
2D-lidar production fallback.

### 9. Large-Scale Realistic Location And Full-Mission Validation (Completed)

Shipped in [v0.4.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.4.0)
on 2026-09-20, closed with item 16. The project owner decided on 2026-09-19
that the project has two requirements and no others (the vehicle never crashes
and always reaches its goal, in truth; the mean flight speed exceeds the
figure of its sensor set, 1.2 m/s on the stereo set and 2.4 m/s on the lidar),
that stage A is closed by the camera profile without GNSS and not by the 3D
lidar it was written for, and that stage B, written for a city, is met by the
imported underground locations.

**Stage A**, the point-to-point mission on Urban Circuit Practice 01 on the
default sensor set, with no lidar on the vehicle, no static map and no GNSS,
headless, five flights on one commit with nothing changed between them: r579
to r583 on 7e95336e, the repository's defaults with no profile variable set
(the manifests record `stereo_tof`, `stereo_tof`, `visual_inertial` and a clean
checkout). Five of five complete and collision-free; mean flight speed
1.58/1.79/1.60/1.60/1.48 m/s against 1.2; the true position 1.42, 1.14, 1.37,
0.52 and 0.47 m from the goal at its acknowledgement; no failing line. The
stage was written for a release commit: 7e95336e is the release candidate; the
tag, the version and the push are the project owner's.

**Stage B**, a large and varied realistic location as the full-system
validation environment.
That is what the imported DARPA SubT locations are
([`environment_candidates.md`](environment_candidates.md),
`environments/environment_manifest.yaml`): Urban Circuit Practice 01, Cave
Circuit Practice 01 and Finals Prize Round World 07, each under CC BY 4.0
with a committed, SHA-pinned inventory of every transitive resource's
license, each imported through one pipeline that derives the collision world,
the textured world, the occupancy and the ESDF from the same source bundle.
Urban Circuit Practice 01 (605 x 528 x 73 cells at 0.5 m: multi-level rooms,
corridors, bends, two shafts, entrances at different heights) has been the
project's validation environment since item 12: every acceptance series of
items 12, 13 and 14 was flown on it with no static map, first on the 3D
lidar and now on cameras, with physical collision detection, the planner's
and the controller's diagnostics, the real-time factor and the CPU and GPU
budgets recorded on every flight, and with no route script and no exception
for its geometry anywhere in production code. The generated grid city was
removed from the repository in item 15 stage 0.

What the stage's text asked for and was not done: the mission has been flown
from one start to one goal, not from several placements, and the cave and the
finals world are imported and load but have not been flown. Neither is
required any longer; a second placement or a second location is a scenario
file away when a change needs one.

### 10. Architectural Review And Optimization (Completed)

Closed on 2026-09-16 on the urban point-to-point mission with the 3D lidar
and no static map; the measurements are in
[`resource_budget.md`](resource_budget.md) and [`performance.md`](performance.md),
the gates in [`testing.md`](testing.md). Every flight records what its
processes consume and what each transport hop's delivery took, and the
mission check bounds the tick (30 ms p50, 45 p95), the record's coverage,
the onboard processes' memory growth and the memory hop's delivery. Measured
at the r352 to r356 series: the onboard processes use 3.0 to 3.4 cores at
p50 and 0.75 to 0.83 GiB, the GPU 39 to 41 percent of an RTX 3060 Laptop,
DDS delivers every hop in 0.06 to 1.3 ms at p50, and the obstacle memory
transports at the scan rate so the observation age is 184 to 200 ms at p50
against the 600 ms the braking contract charges, from 404 at 2 Hz. Along the
way the tick went from 55 to 23 ms at p50 (one collision oracle per path),
the position estimate from 0.11 s ahead of the true pose to 0.01 s
(`EKF2_GPS_DELAY 0`) and the vertical law from 2.0 to the measured 1.4 m/s².

Known leftovers, measured and not gated (those still open are in
[`technical_debt.md`](technical_debt.md)): the loop runs near 43 Hz with about
80 percent of ticks over the 20 ms deadline and no single bottleneck left;
the planner spends its whole 150 ms budget, so the p95 check measures the
configuration; a holding vehicle drifts 0.37 m at p95 while the rest
clearance rule keeps 0.27 m (measured on 2026-09-25 as the takeoff spool-up;
the hover's own figures are in the register); the ordinary no-route holds sit at 3 to 13
percent against the 3 percent check and route availability at 92 to 96
against 97; the 2D obstacle memory node is still selectable by the launch
files, fourteen sources sit near the 1000-line cap and 226 lie flat in
`src/`.

### 12. Persistent Full-3D Strategic Navigation (Completed)

Shipped in [v0.2.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.2.0)
and [v0.2.1](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.2.1)
on 2026-09-14; the laws in force and the validated series are in
`CHANGELOG.md`, the contract checklist in
[`navigation_architecture_remediation.md`](navigation_architecture_remediation.md).

One navigation architecture for static and no-static maps with no
environment-specific planner mode and no location knowledge. The planner
consumes a global sparse world-fixed `RawOccupancy3D`; confirmed `Occupied`
cells and the physical hull are its only hard constraints, `Free` and
`Unknown` are identical in traversability and cost, and the exact capped
`KnownObstacleDistance3D` supplies soft clearance evidence only. Unknown-space
safety is one sensor-and-braking inequality, speed times latency plus stopping
distance plus margin within the guaranteed lidar range, enforced as a hard
translational speed bound in host and CUDA dynamics and in the route ETA model.
One persistent sparse D* Lite planner over an adaptive 26-connected lattice
retains search state across a moving start and raw updates, publishes an
incumbent independently of convergence, and refines predicted 3D execution
time with the shared station/time model. One `ActiveIntent3D` owns the mission
route. `ExecutionSupervisor3D` owns the sole `RouteExecutionManager3D`, the
tagged execution variant with its pure reducer, and the atomic
`CommittedExecutionAuthority3D` with a certified braking fallback. The ROS
component is a composition adapter over independent world, route, and MPPI
runtime targets, and domain transactions are tested through executable APIs.

Accepted at closure: the raw world and distance evidence, the persistent
planner, the route owner and execution plan contracts, the contact law, the
honest vertical dynamics, the body-clearance bound on the progress floor,
immediate blocked-route replacement, the autopilot contract with `px4_msgs`
confined to the PX4 adapter, and the controller-dynamics mission checks.
Closure evidence: five urban no-static point-to-point flights on `9ab94040`
(r288 to r292) and five on `46823cac` (r303 to r307), no collisions, no
execution-ownership gaps, planner p95 between 153 and 163 ms, mean flight
speed between 2.72 and 3.19 m/s.

Not repeated at closure and carried into item 9 stage A: the three-run
grid-city gate (that world has since been removed), the 97 and 99 percent
availability targets (measured 88 to 95 percent after bootstrap), and the
cooperative re-flights. The technical debt measured during closure is listed in
item 10. Since 2026-09-19 the availability targets are measurements and no
longer anyone's gate (item 9), and the cooperative re-flights wait for item
15.

### 13. GNSS- And Magnetometer-Denied Lidar-Inertial Navigation (Completed)

Shipped in [v0.3.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.3.0)
on 2026-09-17, closed on the urban point-to-point mission with the 3D lidar
and no static map; the profile, the estimator and its health are in
[`localization.md`](localization.md), the checks in [`testing.md`](testing.md).
`LOCALIZATION_PROFILE=lidar_inertial`, the default of every single-vehicle
flight since, flies on the IMU and a lidar-inertial estimator alone, through the autopilot's external-odometry interface, with
GNSS, magnetometer and simulation-heading fusion off (`EKF2_GPS_CTRL 0`,
`EKF2_MAG_TYPE 5`, `EKF2_EV_CTRL 11`, `EKF2_HGT_REF 3`); the mission check
proves the profile from the logs and reports the estimator's health, and a
scan that does not register is not published, so a lost estimate reaches the
stack as the autopilot's withdrawn position and the existing pose-age
revocation. Measured at the r430 to r434 series on 5a113bc5: no crash,
2.57/2.97/2.58/2.78/2.80 m/s, the autopilot's estimate 0.15, 0.18, 0.22, 0.19 and 0.18 m from the true pose across
the track at p95 (GNSS baseline 0.19 to 0.25), the estimator's own 0.06 to
0.17 m, tick 24.1 to 25.0 ms at p50, the estimator at 0.5 cores and 59 MiB;
the profile, health, dynamics, resource and transport checks green on every
flight, the known reds of the stack (no-route holds 3.9 to 9.2 percent,
route availability 90 to 96) as before, and r433 without the route-volume
witness, which reads the controller's sampled positions and not the estimate.

Deferred with the measured reason: loop closure, because the drift does not
grow with the flight's length over the 400 m mission (0.1 to 0.2 m at the
goal, accrued along one bare corridor, not with the distance). Known and not
gated: the corridor at x 30 to 62 leaves its axis to the IMU, where the
estimate drifts 0.08 to 0.22 m; the along-track check reads at its own
resolution (-0.029 to +0.013 s over r415 to r434 against 0.02); and the flights that lost
the track while the estimator was set (r386, r387, r399 to r401, r411 to
r413) were each an ordering or timing fault of the scan and IMU streams,
not of the registration.

### 14. Camera-Based 3D Perception Without Lidar Or Static Maps (Completed)

Shipped in [v0.4.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.4.0)
on 2026-09-20, closed on 2026-09-19 on the urban point-to-point mission with
no lidar on the vehicle and no static map; the design, the measurements
behind it and what is known to remain are in [`camera_perception.md`](camera_perception.md), the
vision path of the memory in [`obstacle_mapping.md`](obstacle_mapping.md), the
sensors in [`gazebo_simulation.md`](gazebo_simulation.md). The vehicle carries
a forward stereo pair (1280 x 960, 120 degrees, 0.20 m baseline, 7.5 Hz) and
two 8 x 8 time-of-flight sensors that look up and down (2.8 m);
`stereo_depth_node` recovers depth by semi-global matching and hands the raw
world the same beam observations the lidar produced, so the obstacle memory,
the raw snapshots, the persistent planner, MPPI and the execution core run
unchanged. Above the sensor boundary three things changed: the braking
contract reads the range of the sensor whose field holds the motion (6.4 m of
confident depth forward, 2.8 m vertically), a gaze policy turns the heading to
the motion, and a motion the vehicle does not face answers to what memory has
observed along it. This sensor set is the default of every flight since
(`CAMERA_PROFILE=stereo_tof NAVIGATION_SENSOR_PROFILE=stereo_tof`); the 3D
lidar stays available on request, and single-vehicle flights on the stereo
profile use the `gnss` localization profile until item 16.

Measured at the r506 to r510 series on 948d4df2, lidar absent from the model:
mission complete and no crash in five flights of five,
1.64/1.48/1.61/1.59/1.67 m/s against the 1.226 m/s gate (half of the 2.452 m/s
the contract admits forward), route availability 97.6 to 98.8 percent against
the 90 percent floor, no-route holds 1.2 to 2.5 percent, planner p95 152 to
158 ms, tick 20.8 to 21.4 ms at p50; 95.5 to 97.1 percent of the flown path
had been observed before it was entered (90.5 to 92.0 by the pair, 3.8 to 5.5
by the time-of-flight sensors); the shafts were climbed at 0.81 to 0.97 m/s at
the median, above half of the 1.29 m/s the time-of-flight range admits;
perception latency from exposure to the tick 300 to 320 ms at p50, 464 to
496 ms at p95; the depth node 1.4 cores, the onboard processes 2.3 cores at
p50 without it. The control series of the lidar profile on the same commit,
r511 to r515: 2.65 to 2.82 m/s, no crash. The final series on the defaults,
with no profile variable set (r523 to r527 on cd461d01): five of five, no
crash, 1.32/1.17/1.43/1.57/1.44 m/s, route availability 98.2 to 99.2 percent,
tick 21.8 to 23.5 ms at p50. Between the two series a first attempt at the
final one lost r518: a timestamp reacquisition left the vehicle on its
resident horizon for 1.7 s, and that horizon flew the route's turn with the
pair still facing away. A published horizon since may not carry speed along a
motion its own planned heading leaves unseen, which is what the difference in
speed between the two series is. Shadow comparison against the lidar
memory (stage 2): occupied precision 97 to 98 percent within one voxel,
recall 96 to 99 percent inside the third of the lidar's volume the vision
memory observes.

Known and not gated: the mean speed gate of 1.226 m/s, and the requirement of
1.2 m/s that replaced it, is missed by one flight of the final five
(1.165 m/s); the evidence age exceeds the 600 ms the contract charges
on about 1 percent of the ticks (624 to 832 ms at most) on a workstation that
holds a real-time factor of 0.9 beside the render, the image bridge and the
matcher; lateral tracking p99 0.305 and 0.320 m in two flights of five against
0.25 m; the closest pass to truth occupancy was 0.41 to 0.75 m from the
vehicle's centre to a 0.5 m voxel's centre against 0.84 m on the lidar; a
faced motion between the pair's field and a time-of-flight cone (52.4 to 67.5
degrees of elevation) is flown at the unobserved speed of 1 m/s, because
the pair is mounted rigidly and only the heading turns it: a tilt servo on
the pair or a third time-of-flight sensor would close that gap, and neither
is scheduled; a motion the vehicle does not face is flown only through space
memory has observed, so the vehicle turns before it enters unseen space
sideways or backwards where the lidar flew every direction alike; the
multi-vehicle launch carries the same defaults and has not been flown on them,
which waits for item 15 and for a host that renders eight cameras.

### 16. Flight Without GNSS And Without Lidar (Completed)

Shipped in [v0.4.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.4.0)
on 2026-09-20. The vehicle flies the urban point-to-point mission with
no GNSS, no magnetometer, no lidar and no static map: a visual-inertial
estimator on the forward stereo pair is the autopilot's external odometry, and
`visual_inertial` is the default localization profile wherever the stereo
sensor set is the default (the lidar keeps `lidar_inertial`, `gnss` is a
request, the multi-vehicle launches stay on `gnss` until item 15's shared
frame). The estimator, its measurements and its health are in
[`localization.md`](localization.md); the goal-in-truth check in
[`testing.md`](testing.md); real time on the camera profile in
[`gazebo_simulation.md`](gazebo_simulation.md).

Decided before implementation: a stereo multi-state constraint Kalman filter
written on Eigen alone with first-estimate Jacobians (OpenCV in the front end
only), offline replay before any flight, a reference system as an offline tool
and never a dependency, EKF2 the owner of the estimate, no code dependency
between the estimator and the camera perception, and completion by two series
on one commit.

Acceptance on 7e95336e, each flight inspected before the next, no failing line
in any of the ten:

| Series | Flights | Mean flight speed, m/s | True position from the goal, m |
|---|---|---|---|
| Stereo set, no GNSS, the defaults (`visual_inertial`) | r579 to r583 | 1.58 / 1.79 / 1.60 / 1.60 / 1.48 (above 1.2) | 1.42 / 1.14 / 1.37 / 0.52 / 0.47 |
| 3D lidar, no GNSS (`lidar_inertial`) | r584 to r588 | 2.67 / 2.51 / 2.53 / 2.42 / 2.65 (above 2.4) | 0.48 / 0.55 / 0.85 / 0.45 / 0.66 |

No crash and no contact in either. Notes of the first series: the autopilot's
position estimate 0.67 to 1.19 m from the truth across the track at p95 in
four flights (the odometry's drift; the 0.35 m figure was the GNSS profile's).
Notes of the second: route availability 93.4 to 96.7 percent and no-route
holds 3.0 to 6.8 percent, as that profile has held since item 12.

What the stages found:

- **Stage 0.** The autopilot's clock is the simulation's in lockstep and its
  synchronisation with the wall clock was what failed at a real-time factor
  under 1: `UXRCE_DDS_SYNCT 0` and an identity time mapper, reacquisitions 17
  to 0 per flight. The pair's images are taken from Gazebo inside the
  matcher's process, not over the bridge (55 MB/s of DDS), and the GPU is
  polled every 10 s: the real-time factor went from 0.84 to 0.93 to 0.97 at
  the mean. The matcher was not moved to the GPU: it was not what the
  simulator stalled behind. Headroom: 1.5 busy cores beside a flight change
  nothing; the pair at 15 Hz costs 0.05 to 0.1 of real-time factor and at
  30 Hz real time is not held. Four navigation defects of the camera profile
  were repaired on the way (a steep motion judged with the forward margin, a
  memory revision published under two stamps, low-speed refusals of the
  unseen-motion rule, a heading frozen while an arrival rests): five flights
  of five at 1.59 to 1.76 m/s (r539 to r543).
- **A defect older than this item**, found by a probe at 15 Hz that lost the
  vehicle: a planning tick lasted up to 2.5 s (r545; 6 s of resident horizon
  in r536) because the latest scan's returns, a centimetre apart on a wall the
  envelope touches, were each walked against the departure at every body
  position of every segment: 487 ms for one path validation. The scan is
  thinned to the nearest return of every 0.05 m cell and the walk made once
  per interval: 15 ms, the longest tick 226 ms (r548).
- **Stage 1.** Recorder, recordings and the offline replay under
  `log/tools/vio`; the frame stamp calibrated to the IMU (+4 ms, two records);
  the filter on Eigen alone with first-estimate Jacobians and its unit tests;
  the numbers in [localization.md](localization.md). The reference system
  was not run on the recordings: OpenVINS without ROS needs Ceres, which
  builds from source, and Boost.Filesystem, which the container image does
  not carry, and then a runner for these records; the attempt stopped there,
  as a tool and not a criterion. The filter's drift, 0.1 to 0.4 percent of the
  path, is at the level such systems publish.
- **Stage 2.** `visual_inertial_shadow` and the goal-in-truth check: five
  flights of five (r555 to r559), the estimator 0.53 core, 0.17 to 1.73 m from
  the truth after 400 to 490 m.
- **Stage 3.** `visual_inertial` with the lidar perceiving: the heaviest
  configuration (real-time factor 0.83, so its speeds of 1.9 to 2.4 m/s are
  not the lidar set's). r561 did not reach its goal: the autopilot threw the
  odometry away after a 0.4 m correction and reset its position by 1.19 m;
  fused with the noise a frame's update moves the pose by (0.3 m) five flights
  of five reached their goals, 1.19 to 1.62 m from them in truth (r566 to
  r570). The time-of-flight ranges are not fused: the vertical is the
  best-held axis.
- **Stage 4.** First flights with no lidar, no GNSS and no magnetometer: no
  crash, 1.41 to 1.60 m/s, but two of six were acknowledged 1.97 and 2.31 m
  from the goal in truth (r572, r575): the heading had walked 2 to 4 degrees.
  The filter had been told a gyroscope eighteen times noisier than it is; with
  the gyroscope's own noise the recorded flights end within a degree and
  0.25 to 0.89 m.

Known to remain. The estimate drifts 0.1 to 0.4 percent of the path and the
vehicle was acknowledged up to 1.42 m from its goal in truth against a 2.0 m
capture radius: an odometry without loop closure has no bound, and a mission
several times longer needs long-lived points in the filter's state or a map to
relocalize against (a deep rework). r587 flew 2.42 m/s against 2.4. No
reference system has been run on the recordings. The multi-vehicle path is
not flight-verified on cameras or without GNSS (item 15). The register of
what is set aside, with the class of every entry, is
[`technical_debt.md`](technical_debt.md).

### 17. Flight In Degraded Visual Conditions (Completed)

Shipped in [v0.5.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.5.0) on 2026-10-10; closed on 2026-10-03 on 6e7ea775. The camera vehicle
flies the urban point-to-point mission in a location with no light but the
one it carries, under a light that flickers in every flight, and comes home
when that light fails or when its battery will not last to the goal; with its light gone for good it descends and stays whole. The
ordinary flight of the repository is that dark flight. The estimator in the
dark is in [`localization.md`](localization.md), the perception in
[`camera_perception.md`](camera_perception.md), the scenarios in
[`scenarios.md`](scenarios.md), the checks in [`testing.md`](testing.md), and
every number in [`specification.md`](specification.md).

Built, by stage, each decision the smallest change found:

- **Stage 0, the contract reads the frame** (42f5b375, 70b737a1). The
  forward range and the evidence age of the braking contract are measured
  from the sensor's latest frame (specification K9). Both series re-flown on
  it: the stereo set 1.84 to 1.91 m/s (r747 to r751), the lidar 2.59 to 2.85
  with one flight at 2.26 (r752 to r756).
- **Stage 8, darkness in the memory.** An occupancy not confirmed decays, 30 s
  per confirmation it collected (01780e58, 88777c43, K10). A stereo frame the
  contract reads as blind for 2.5 s marks the frustum it looks into as
  observed unobservable: occupied evidence without free space, never over
  the vehicle's own cell or the way it came (8f6535ad to 2d91c391, K14). The
  planner's budget was measured before it (6306 updates, none over 185 ms)
  and left as it is.
- **Stages 1 and 3, a dark world and a light on the vehicle** (b5562e4d to
  a60388d9). The location without its ambient fill
  (`WORLD_ILLUMINATION=dark`), the cameras' noise and automatic gain, a match
  within the image's noise refused as an observation, and a spot light on
  the airframe over the pair's whole field. Five ways of lighting were
  compared on range, price and average power
  ([`illumination_options.md`](illumination_options.md)): the strobed
  near-infrared flood synchronized with the global shutter gives the full
  6.4 m at about 1.5 W on average, against 15 to 100 W for a continuous
  flood and 6.5 W for the lidar, for some tens of dollars (F12). The
  confident depth re-measured in the dark by that light stays 6.4 m (K7);
  with the pair's noise in effect (A12) it is 5.2 m (r1476, item 29).
- **Stage 2, surfaces the matcher cannot match** (d663be63). The curve of
  the matched share against texture is in
  [`camera_perception.md`](camera_perception.md): a texture-poor surface
  gives absent depth, not wrong depth, the contract's range falls with what
  the frame observes, and a uniform panel across the route entered the
  memory whole and was flown over (r783). No remedy is built (F13).
- **Stage 4, the time-of-flight ring** (a2a4433e): four more 8 x 8 sensors on
  the horizontal, in the same contract with no new rule; 99.9 percent of the
  flown path observed before it was entered (r784).
- **Stage 5, the light fails.** The injector (`scripts/carried_light.py`,
  293af128) dims and darkens the carried light by a seeded schedule, never
  announced; `scripts/camera_stream_faults.py` (37fa7f52) drops and delays
  the pair's frames through a relay. The vehicle knows its battery's charge
  and nothing else. The mission monitor weighs the charge against the way to
  B (K11) and judges the light from the frames (K12); either gives B up for
  the start through item 19's substitution (0e09f0f6). The time-bound
  return is gone, and with it every reading of the run's window by the
  vehicle (I8, A8). The ladder: stop (the contract), hold (K15), declared
  dead reckoning on the barometer's height (K13, cfae95f9 to 088d89c3),
  lost for the flight once it is spent (04295345), and a level descent at
  0.5 m/s after three seconds of it (K19, fabbd802, 35ab7244, 6e7ea775);
  [`localization.md`](localization.md). On the way home the vehicle flies
  back along the trail it flew out on, a point every 5 m, each a goal in its
  own mission epoch (K20, 6d7af22d): the planner's routes through unknown
  space had led a returning vehicle back into the dark (r894, r907).
- **Stage 6, a position reset of the autopilot** (3732b0ec): not built. Every
  reset over 3 m flown was the autopilot fusing a camera estimate that came
  back wrong after it had been lost, which K8 and K13 now keep silent; a
  reset up to 3 m is flown on (K1).
- **Stage 7, a zone that fails the light (removed on 2026-10-03)**
  (2b5d1658, 600d5f67): a region in the injector, the "magnetic anomaly",
  in which the vehicle's own light was halved six times across a falloff
  and out in the core, nothing of it known to the vehicle. One stood off
  the way to B in every ordinary flight, and one laid over B was a scenario
  of its own. It was accepted with the item (the tables below) and then
  removed by the project owner with its scenario, its switch and its RViz
  markers: a vehicle whose own light fails goes blind in every direction
  and cannot tell the place from a failed light, so a zone only ever sent
  it home, which the severe failure's scenario already checks. What the
  zones taught stays: the contract reads the frame's light, darkness is
  marked in the memory, a blind vehicle holds and judges its light.
- **The ordinary flight is dark** (bab016ee, A10): no ambient light, the
  carried light under the moderate flicker. Since 2026-10-03 the lit
  location is not selectable at all (the owner's rule).

Found by the flights and repaired on the way:

- **The estimator under its own light.** A light that moves with the cameras
  breaks the brightness constancy the tracker assumed: dark flights ended 2.1
  to 2.3 m from their goal. The tracker follows the frame's texture
  (214507c9; replayed on recorded flights 0.22 m against 2.96 m in the dark).
- **The goal's capture** latched on a vehicle crawling past 1.9 m from its
  goal; it waits for the approach to end (8de52e31).
- **The heading swung past its target** 14 to 37 times a camera flight: the
  offboard handed the autopilot a yaw sampled ahead on a horizon that starts
  at the measured one. It hands the yaw rate planned one rate-loop lag ahead
  (a130c02d, b2b24425, K17): no overshoot, 10 percent of the flight not
  facing its motion against 23 to 46.
- **A contact approached at the contact floor.** The 1 m/s a vehicle may
  leave a contact at also let it approach one: a rotor on a door's lintel
  (r837). A point the body nears is reached at its own tube (241e08bc, K18).
- **A stale stop beside walls.** The seed's box exemption bisected every
  contact pose per voxel; ticks of 250 to 700 ms let a stop go stale and the
  resident horizon met a wall (r804). One depth, no bisection (d7b39dc0).
- **The light judged late.** Read on the contract's range, which the memory
  raises back along the flown path, the severe failure was judged 1.5 to 3
  minutes late (r859, r860); the judgment reads the frame alone (5931dc52).
- **A hold that moved.** Holding on dead reckoning the vehicle moved 0.2 to
  0.6 m/s in truth with an estimate that stood still, and met walls a metre
  or two away (r856, r878, r879, r927, r932). The accelerometer across the
  rotor axis reads the rotors' drag, the body's velocity times 0.106 1/s
  (correlation 0.96 on recorded flights), and the filter fuses it every
  frame (bea5bb79, K21): replayed with the frames blanked, 10 s of dark
  drift 0.5 to 1.1 m against 1.0 to 5.3 m. A frame under 20 features aids
  nothing (c8241f00, K13): six points of the imager's noise had read as
  health to a landed vehicle, which took off blind (r933).
- **A failure on the pad.** An outage in the estimator's first seconds made
  the autopilot reset by 3.4 m and the flight never left (r924); the
  injected schedules count from when the vehicle is airborne (78d36dea,
  F14).
- **Landed and then lost.** A landing judged a crash when the autopilot's
  velocity drifted at rest (r819); an estimator that came back 35 m off
  (r820); the autopilot's landing mode tipping a landed vehicle over (r881).
  Each is in the ladder above.
- **The crash judge** itself: since the owner's rule of 2026-09-29 every
  contact is a crash but a landing on the ground or a floor (A9).

Acceptance on 6e7ea775, forty flights, each inspected before the next, the
speed on simulation time, positions in truth (the zones that failed the
light were part of these flights and were removed afterwards):

| Ordinary series | Flights | Mean flight speed, m/s | True position from the goal, m |
|---|---|---|---|
| Stereo set, dark, moderate flicker, a zone off the way | r949 to r953 | 1.79 / 1.84 / 1.90 / 1.83 / 1.85, mean 1.84 | 0.99 / 1.08 / 1.32 / 1.32 / 0.86 |
| 3D lidar | r954 to r958 | 2.55 / 2.56 / 2.68 / 2.63 / 2.26, mean 2.54 | 0.74 / 0.61 / 0.92 / 1.03 / 0.36 |

| Scenario (stereo set) | Flights | What ended the way to B, at s of simulation (flown, m) | Way home, s (m) | True position at the end, m |
|---|---|---|---|---|
| A long flight under failures: B, then the start | r959 to r963 | nothing: 853 to 1177 m at 1.73 to 1.83 m/s | — | B 0.83 / 0.94 / 0.78 / 1.11 / 1.24; the start 0.51 / 0.73 / 0.63 / 0.41 / 0.45 |
| The light lost | r939 to r943 | the level descent, 6.4 to 7.9 s after dead reckoning began | — | whole; touched down at 0.51 to 0.59 m/s, 0.63 to 0.95 m from where dead reckoning began |
| The severe failure | r944 to r948 | `unreliable_light` at 77 / 78 / 49 / 76 / 64 (111 / 116 / 63 / 104 / 82) | 86 / 71 / 12 / 58 / 27 (116 / 103 / 16 / 89 / 34) | the start 1.50 / 1.00 / 0.44 / 1.06 / 1.58 |
| A zone over B | r964 to r968 | `unreliable_light` at 225 / 268 / 284 / 213 / 240 (392 / 498 / 519 / 391 / 451), 5.6 to 7.1 m from B | 197 / 221 / 209 / 186 / 264 (356 / 404 / 420 / 371 / 511) | the start 0.69 / 0.62 / 0.63 / 0.69 / 0.82 |
| A low battery at launch | r969 to r973 | `battery` at 21 to 23, 20 m in | — | the start 0.38 / 0.63 / 0.43 / 0.45 / 0.43 |
| A goal outside the location, 720 s of light | r974 to r978 | `battery` at 174 / 122 / 190 / 193 / 131 (319 / 204 / 340 / 347 / 233) | 117 / 74 / 123 / 134 / 87 (258 / 160 / 265 / 269 / 174) | the start 0.43 / 0.33 / 0.43 / 0.62 / 0.44 |

No contact in the forty, no return and no light judged unreliable in an
ordinary flight, the zone off the way never nearer than 19.4 m (its dim
region ends at 17.5), and every return's trigger and moment in the log. One
lidar flight missed the speed target, 2.26 against 2.4 m/s (r958): 35.5 s in
the room of the shaft at (53, -7), the register's entry, the price of free
unknown space in an occluded dead end. The budgets held against stage 0's
series (r747 to r756): the tick 20.8 to 21.6 ms at p50 and 27.4 to 29.0 at
p95 on the cameras against 21.5 to 23.1 and 28.5 to 30.0, 23.2 to 24.3 and
30.6 to 33.2 on the lidar against 23.7 to 24.2 and 31.2 to 32.5; the onboard
processes 4.52 to 4.75 cores at p50 and 1001 to 1042 MiB on the cameras
against 4.62 to 5.04 and 961 to 1026, 3.59 to 4.00 cores and 833 to 943 MiB
on the lidar against 3.68 to 3.96 and 817 to 859. The light's energy is in
[`illumination_options.md`](illumination_options.md): about 1.5 W on average
for the strobed near-infrared flood.

After the acceptance, on 2026-10-03 and 2026-10-04, by the owner's decisions
and one repair, all of it flown again:

- **The sensors' mount** (8f7cedfd, specification K22). What item 19 had
  recorded as a spurious occupied layer over the staging base was the whole
  obstacle memory standing a voxel above the world, on both sensor sets: the
  x500's base_link stands 0.24 m above the model's origin, and the lidar and
  the camera set had been included by the model frame's numbers, 0.24 m
  under where the stack's extrinsics place them. Every surface was laid
  0.24 m too high, which gave clearance to floors and took it from ceilings.
  Mounted against base_link, the memory is level with the truth grid within
  about 2 cm (r980, r993).
- **No forgetting by time** (03e02055, K10): the memory's decay is off and
  stays off; what is transient is item 21's.
- **The zones that failed the light are removed** (61e9d3db), and the
  location's own light never comes back (d7bcef66).
- **Both ordinary series on all of it**, every flight counted by the host's
  measured verdict (A7):

| Ordinary series | Flights | Mean flight speed, m/s | True position from the goal, m |
|---|---|---|---|
| Stereo set, dark, moderate flicker | r983 to r987 | 1.74 / 1.97 / 1.94 / 1.90 / 1.89, mean 1.89 | 0.80 / 1.25 / 1.25 / 0.90 / 1.00 |
| 3D lidar | r988 to r992 | 3.12 / 2.57 / 2.68 / 2.71 / 2.48, mean 2.71 | 0.19 / 0.36 / 0.69 / 0.51 / 0.71 |

  No contact and no return. The lidar is over its 2.4 m/s on every flight;
  the tick stands where it stood, 21.3 to 22.2 ms at p50 on the stereo set
  and 23.2 to 24.6 on the lidar; route availability 97.5 to 98.4 percent
  and holds 1.5 to 2.6 percent on the stereo set.

On 2026-10-05 to 2026-10-08, by the owner's decisions, for the release:

- **The battery is weighed against the way home** (70ac7a0e, specification
  F7, K11): the way to B is not known until it is flown, so the vehicle
  flies on while its charge covers 1.1 times the way home's estimate and
  turns when it no longer does; a battery only in the scenarios that test
  one. Flown at 1.0 on 52dc179c: the low battery (240 s) turns 61 s in at
  101 to 103 m with 155 s left against 142 estimated home, and is home at
  0.28 to 0.58 m with 104 to 114 s left (r1140 to r1144); the goal outside
  (720 s) turns 211 s in at 389 to 404 m with 485 s left against 442, home
  at 0.33 to 0.41 m with 354 to 364 s left (r1145 to r1149). Both ordinary
  series on the same commit, now without a battery: the stereo set 1.818 to
  1.918 m/s (mean 1.850), 1.00 to 1.38 m from B (r1130 to r1134); the lidar
  2.420 to 2.891 (mean 2.607), 0.26 to 0.71 m (r1135 to r1139); the other
  three scenarios once each (r1150 to r1152).
- **The RViz evaluation overlay** (specification K26, [`rviz.md`](rviz.md)):
  the mission's events published by the nodes that decide them, and over
  the RViz view, in its top left corner, what the vehicle decided, the
  carried light's bar and charge, and the vehicle's estimate against the
  truth as two trails (white and green), and what the vehicle sees beside
  what the light was set to. It costs 0.20 cores at the median and runs
  only where RViz is open. The four scenarios recorded with it on dfe7121f
  are in `log/videos/2026-10-08/` (r1182 to r1185), every flight counted by
  the verdict ([`scenarios.md`](scenarios.md) says what each shows).
- **Darkness told apart, and the recording second for second** (2026-10-08):
  what the vehicle sees is the frame's share, not the measured range with
  its floor at the margin (`SEES 4 %` in full dark, where it read 31 %); a
  blind frame's stereo returns never reach the memory; the memory tells an
  occupancy no measured return has hit from a surface and RViz draws it grey
  (specification K14, K26, 5934e5ca); every frame of a recording shows its
  own moment of the flight (A11, 633e77a1). The acceptance on 18ba583c, the
  stereo set at 1.0: 1.822 to 1.995 m/s (mean 1.897), the true position 0.76
  to 1.21 m from B at its acknowledgement, no contact, every flight counted
  (r1186 to r1190). The long flight to B and
  back and the goal-outside flight are set aside (A8).
- **A floor touched in flight is a crash, the clearance law carries the
  estimate's vertical error, the way home at 1.5** (2026-10-09, A9, K27,
  K11, 0a332c4d; the offboard split into three sources, acaa4b1f; its mode
  stream kept through a planner-loss hold, b48f89eb). The acceptance on
  b48f89eb, the stereo set at 1.0: 1.640 to 1.878 m/s (mean 1.750, the
  clearance law under K27 holding the reference under 2 m/s in 27 percent
  of the ticks against 11 before), the true position 0.74 to 1.66 m from B at
  its acknowledgement, no contact, every flight counted (r1197 to r1201). The four scenarios recorded again on it are in
  `log/videos/2026-10-09/` (r1191, r1194, r1195, r1196): the low battery now
  turns 72 s in with 140 s against 128 estimated and is home with about 81 s;
  two light-lost takes (r1192, r1193) tipped on uneven ground four seconds
  after a level touchdown, the known risk of the blind landing
  ([technical_debt.md](technical_debt.md)). r1194 stood, on a slope of 12
  degrees, and its estimate ran 100 m away in four seconds: the rotor-drag
  model read the ground's friction (2.3 m/s² across the rotor axis) as 21
  m/s; readings beyond any flight's drag are left out now (K13, 208ab74e),
  and the acceptance on 5dd839b4 holds: 1.576 to 1.772 m/s (mean 1.700), the
  true position 0.79 to 1.79 m from B at its acknowledgement, no contact,
  every flight counted (r1205 to r1210). The
  light-lost scenario was recorded again as r1211 (89ac0f10: the overlay's
  `LANDED` by the truth, the recording ending with the mission's result).
- **Flights under the host's load** (specification A4): a flight is watched
  while it flies and stopped when the load slows it, and flown again when
  the host is quiet (`tools/fly_until_valid.sh`, `tools/record_until_pass.sh`).

Known to remain. The lidar vehicle's return from a goal outside the location
is not flown: the proof cannot hold a closure the size of a location and the
lidar carries no light battery (F15, the owner's decision). Dead reckoning
still moves the vehicle, 0.6 to 1.0 m in the 6 to 8 s to the ground: a hold
nearer a wall than that is not covered. An outage in the estimator's first
seconds on the pad is not survived; the scenarios do not inject one. The
shaft room costs the lidar's speed its tail. No smoke (item 18), no moving
obstacle (item 21). The register with the class of every entry is
[`technical_debt.md`](technical_debt.md).

**Repaired after** (the technical-debt goal, 2026-10-10 to 13): the frames
warn of a fading light, the contract reading the light's lit range over
the depth and its share against the gain the driver applies (K15); the
time-of-flight ring keeps surfaces off the body from the first moment of
dead reckoning through the level descent, closed on the range it reads
(K19); the ring's units carry the cameras' visibility mask. Accepted on
the final commit: the light lost five times (r1384 to r1387, r1389: whole, 0.74 to 1.14 m of drift in 5.3 to 8.6 s of dead reckoning, the body's least true clearance 0.26 to 0.56 m), the loss beside a wall five times (r1390 to r1394: no contact, 0.60 to 1.23 m of drift, the least clearance 0.22 to 0.49 m), the light's failure five times (r1397, r1402 to r1405: home 0.77 to 1.28 m from the start by the truth). r1387 lay armed on the staging platform's edge after its blind landing: PX4's land detector, which a quarter of the thrust on an edge does not satisfy.

### 18. Flight Through Transient And Scattering Obstacles (Completed)

Shipped in [v0.6.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.6.0) on 2026-10-24; closed on 2026-10-17; accepted on 2026-10-16 (76367bee) on both
sensor sets and flown again on the stereo set on 2026-10-17 (7bc3941b, the
estimator's heading and the pair's principal point repaired). Smoke is a model
the sensors read (A13); the lidar reads a plume by its echo and thin smoke
through it (K37), the stereo set detects smoke on its time-of-flight ring
(K38); the blocked corridor sends the lidar set home by the proof (the
ladder that sent the stereo set home, K40, was withdrawn by the owner on
2026-10-18: smoke is what makes space not free, nothing more), the smoky
location is crossed without contact. What was asked for and how it was built is kept below as it was
written; this is what came of it.

**Type:** dependent realism stage, with one repair that does not wait for it.

**Hard prerequisites:** item 17 stage 0 for stages 1 to 4 (smoke is detected
through the measured range); item 17 stage 8 for stage 0 below, whose fail
evidence and restated invariant it applies to smoke and the lidar. The
memory's decay by time, which this item was first written on, is switched
off since 2026-10-03 (specification K10): how a mark of unobservability
fades is settled here with item 21's transient class, not assumed.

**Validation environment:** Urban Circuit Practice 01, the point-to-point
mission, on both sensor profiles.

Two readers of the v0.4.0 release found the same hole from opposite sides. One
asked what the obstacle memory does with a person walking through the frame;
another asked what smoke would do to the vision. The answer to both is the
same, and it is not about the sensor: an obstacle that was there and is not
any more stays in the map. Smoke adds two things of its own — it blinds the
active sensors as well, and it looks like a surface — which is why it gets an
item and not a paragraph.

**What the memory already does, stated precisely, because this item was
first described wrongly.** `obstacle_memory_3d.cpp` scores every voxel by
hits and misses: a free ray through a voxel lowers its score by
`miss_weight`, and a Schmitt trigger returns it to free at `free_score`
([`obstacle_mapping.md`](obstacle_mapping.md)). A person who walks away is
therefore cleared as soon as rays pass through where they stood.
`forgetDynamicVolumes` erases the volumes of known dynamic agents, the
cooperative vehicles whose positions arrive by intent. What is missing is
narrower than "no forgetting": clearing needs re-observation, so a voxel
never looked at again is occupied forever, and nothing distinguishes an
occupancy confirmed by a thousand scans from one that collected two hits and
vanished. The planner treats both as a wall — a person crossing the frame is
a route replacement, and a trail left where the vehicle does not return is a
wall for the rest of the flight. Smoke is the case that rays cannot clear at
all while it lasts, because to a stereo pair it is a surface.

Three independent axes, decided by the project owner on 2026-09-23, so
that no one builds the item as a mode of one sensor. **Smoke is a switch of
the scenario**: particle emitters in a variant of the location, over the
ordinary point-to-point mission, which does not change. **The perception
profile is the vehicle's**: the stereo set or the 3D lidar, either one flown
into the same plume. **The thermal channel is an addition to the vehicle**,
not a part of the smoke scenario: it belongs to the sensor set that the
scenario tests, and a flight may carry it on either profile or on neither.
The acceptance matrix is the product of the three, not a list of modes.

**What the flights look like once the item lands.** Decided by the project
owner on 2026-09-27, and where it differs from the paragraph above it
replaces it:

- **The smoke sensors are always on board**, on both profiles: whatever
  stages 2 and 3 settle on — the thermal channel, the particle counter — is
  part of the vehicle, not an option of a flight. As settled (F4, 2026-10-17):
  each profile's smoke sensor is its own detection channel, the time-of-flight
  ring on the stereo set and the echo's intensity on the lidar; no particle
  counter; the thermal core, measured in stage 3, is off the vehicle since
  2026-10-17 (R6) and returns with item 32, a heat source in the plume.
- **Smoke is always in the location**: a number of smoky places in every
  flight, so that every acceptance flight exercises the smoke handling, and
  none of them blocks the way from A to B (built on 2026-10-17: the ordinary
  flight's default carries the dense plumes and item 23's moderate rooms,
  `LOCATION_SMOKE_ZONES`; before that smoke was a scenario's switch, which
  the owner's rule of 2026-09-27 overrides); the ordinary mission stays
  reachable. Withdrawn from flight on 2026-10-24 by the owner's rule (F4):
  the ordinary flight is the clear location and no smoke flight is flown;
  the smoke targets stay as the record.
- **A separate scenario blocks the way**: smoke closes the passage to B, no
  route exists, and the vehicle flies home. It exercises the smoke handling
  and item 19's return together, by a cause the vehicle measures.
- **Smoke is drawn in RViz**: every smoky place of a flight is a marker in
  the picture, published by an evaluation component the vehicle never
  reads, so that a person watching sees what the location holds.
  Decided by the project owner on 2026-10-03.
- **Smoke is constant**: where it is and how much of it there is never change
  during a flight, so that the difficulty of the location does not change
  with time. Its shape does, as a smoke grenade's or a local source's plume
  churns, because that is what smoke looks like and what the sensors have to
  cope with. A mark of smoke in the memory is transient (item 21's class): it
  lifts when the vehicle sees through the place again, and how it fades when
  the vehicle does not come back is stage 4's question.

The blocking scenario is where item 19's proof is flown: its flights must
give the goal up by the proof (`trigger=topological`), not by the light's
battery or the light's judgment, and they close item 24.

The navigation invariants hold in the form restated for this item, below.
Vertical motion stays free, and nothing keyed on the vehicle's history is a
rule.

### Stage 0: Smoke And The Lidar In The Memory (Done)

**Built on 2026-10-15** (`lidar_scan_patterns_3d.cpp`, specification K37):
the organized scan is read for its patterns before the memory integrates
it. An aerosol is a hit whose intensity is under half the scan's surface
intensity (the median of its hits') with three or more of its eight
neighbours weak hits within a metre of its range: the beam becomes a miss
to the return and the return observed unobservable, a surface never
measured. A dropout is a bundle of no-return beams of 400 or fewer whose
border returns in three quarters of its beams at a median range of 8 m or
less and a spread of 1 m or less from the first to the third quartile: the
bundle's beams become misses to that range with fail evidence there; a
bundle whose border recedes is an opening, and a no-return beam among
no-return beams stays free to the maximum range. The smoke relay writes the
intensity a lidar's driver reports, the echo over a matte surface's at the
range (one for a surface, a thin fraction for smoke), where the cloud
carries the field. The dropout by material stays designed and unverified:
`gpu_lidar` returns geometry whatever the material.

**Accepted on 2026-10-15** (2c223640): cameras r1517, r1518, r1519, r1522,
r1523 at 1.467, 1.438, 1.451, 1.234, 1.419 m/s (mean 1.402; 1.429 before
the stage, r1485), the goal 0.87 to 1.85 m by the truth, no contact; lidar
r1524 to r1528 at 2.476, 2.577, 2.086, 2.357, 2.807 m/s (mean 2.461
against the base's 2.333, two of five under 2.4 then as now: the clearance
laws hold the lidar in the same places, the register's K27 entry), the goal
0.42 to 0.95 m, no contact. Dropout bundles were read in 4 to 8 of some 165
logged scans a lidar flight (135 to 608 beams), with the limiter profile
unchanged against the base (route clearance 40 to 47 percent of the slow
time, 40 to 44 before). Voids on the way: r1520, r1521 (watchdog at 0.68
and 0.69).


Item 17 stage 8 builds the memory's third kind of evidence, **fail**, and
the invariant restated around it, for darkness. This stage applies them to
what this item adds: smoke on every sensor, and the patterns in which the
lidar fails. A person crossing the frame is transient occupancy, item 21's
class, cleared by the next look and not by its age.

- **The lidar.** A single ray with no return is ambiguous: nothing within
  range, or something that absorbed or deflected the beam — black smoke, a
  matte black surface, glass at an angle, water, a grazing wall. One ray
  cannot tell them apart and the sensor does not know what should have been
  there; only the pattern of returns can. Two patterns are failure: an
  **aerosol**, weak, near, scattered returns across neighbouring rays (the
  `particle_scatter_ratio` model), with the space behind them unobservable;
  and a **dropout**, a bundle of rays with no return surrounded by rays that
  return at moderate range. A ray with no return whose neighbours have none
  either is open space and stays a free ray to the maximum range, as now.

That last line is a change to the lidar's free-ray logic and it belongs to
this stage: a missing return is a miss to the maximum range only when it is
not a dropout. It carries a bonus the simulator cannot check. A matte black
wall that returns nothing is a classic hazard of lidar navigation — the
memory as it stands would integrate it as free and the vehicle would fly
into it — and under the restated rule it is unobservable and closed. But
`gpu_lidar` returns geometry whatever the material, so the case never occurs
in this simulator; the repair is recorded as designed and not verified until
a dropout by material is modelled.

### Stage 0b: Unobservable By Direction, On The Stereo Pair

Added by the project owner on 2026-10-03, and built first: everything the
stereo set does with a local plume depends on it.

The stereo pair does not say "I looked and nothing is there". It gives a
depth where it matched and is silent everywhere else, and its silence is one
for every cause: too far for the light, no texture, smoke, a surface that
swallows the light. Item 17 taught the stack to read that silence for the
frame as a whole (specification K9, K14): a frame that observes too little
is blind, and what it looks at is marked. A local plume fills a part of the
frame. The frame as a whole stays healthy, the directions without depth are
unknown, unknown is free (I1), and the vehicle flies into the plume. The
same hole lets a uniform panel across the route into the memory as nothing
(the register's textureless-surface entry, r783). The lidar's half of this
is stage 0's dropout pattern; the pair has none.

What tells a silent direction that is far from one that is closed, by
measurement only:

- **Its neighbours.** A patch without depth whose border returns surfaces at
  two or three metres, with a sharp edge, is not a corridor: an opening
  shows something of what lies behind it at its rim.
- **The approach.** An opening opens as the vehicle nears it: the light
  begins to reach, depth appears behind the rim. A patch that stays silent
  while the range to its border falls under what the light carries is
  closed. This is the strongest sign and it arrives late, so the speed
  toward a silent patch is bounded by the range to its border, as the
  contract bounds every other motion.
- **A second sensor.** The time-of-flight ring is active and reads in the
  dark to 4 m: a return behind a patch the pair is silent on says the pair
  failed, not the world. An absorbing surface silences both.

A direction judged closed is marked unobservable in the memory, the fail
evidence of item 17, ray by ray and dense enough to close what it covers
(the frustum marking of K14 leaks between its rays, r816).

**The test object is a uniform matte panel** (`BLANK_PANELS`, already in the
repository since item 17 stage 2): lit by the vehicle's own light it is an
even bright patch with nothing to match, close to what a plume's veil looks
like, and it has a collision, so a rule that fails is a contact and not a
harmless pass through air. The rule is settled on it before smoke adds a
shape that churns.

Known and not attempted: a surface that returns no light at all, a matte
black one, looks to the pair like the unlit far end of a corridor until the
vehicle is close. One stereo pair cannot tell the two apart at range; the
speed toward a silent patch, bounded by the range to its border, is what
covers it.

Complete when, on five flights with a panel across the route and five with
one beside it, the vehicle does not fly into the panel, routes around it
where a way exists, and the memory holds it closed from every side it was
seen from.

**Measured and settled on 2026-10-14** (specification F13 rewritten, K36;
`stereo_silent_patches.cpp`, `tools/panel_memory.py`). On the code before
the stage a 3 x 2 m panel across the route entered the memory by its hits
as it is, 44 percent of its face 8 s after the vehicle came within 6 m and
96 percent by the end, and was flown over 0.89 m clear; beside the route 79
percent, passed 0.82 m clear (r1491, r1495): the light's falloff and the
panel's edges give the matcher some structure, two hits make a voxel, and
the ring sees it at 2.8 m. The marking this stage was written for, a silent
patch closed ray by ray where its rim is matched within reach, flat and
round it, closed the dark location when flown: the lamp's shadows, dark
corners and the ceiling bounded by lit walls are such patches too, 417 of
476 and 671 of 764 frames closed somewhere, five million marks, the mission
lost to a loop and a hold (r1496, r1497). It is a prohibition from a wrong
measurement and is not built. Kept is the stage's speed law: a closed patch
holding the frame's centre within 15 degrees bounds the braking contract's
range along the heading by its rim's depth, never under the margin
(`/stereo_depth/silent_range`); past the panel 1.300 m/s with the bound in
7 percent of the frames at 0.5 to 4.4 m (r1498).

**Accepted on 2026-10-15** (944241d3; the memory read by `tools/panel_memory.py`
from each flight's bag):

| Flights | Runs | Result |
|---|---|---|
| Panel across the route, five | r1499, r1500, r1501, r1503, r1504 | no contact, the body 0.88 to 2.63 m clear of the panel, the route over or beside it; the memory held 45 to 72 percent of the face occupied 8 s after the vehicle came within 6 m and 44 to 75 by the end; 1.29 to 1.41 m/s, the goal 0.83 to 1.32 m by the truth |
| Panel beside the route, five | r1505, r1506, r1509, r1510, r1511 | no contact, 0.58 to 3.88 m clear; the memory 77 to 106 percent of the face from the side seen; 1.38 to 1.53 m/s, the goal 0.83 to 1.44 m |
| Ordinary, five | r1512, r1513, r1514, r1515, r1516 | 1.38 to 1.45 m/s (r1485 before the stage: 1.43); no contact; r1514 acknowledged its goal 2.32 m from it by the truth, over the 2 m capture radius: the estimate's drift with the pair's noise (A12), 1.2 to 2.0 m at the end of a flight against 0.7 to 0.9 before it, with the tracked features and the residuals unchanged (p50 170 features, 0.48 px against 0.41); r1495 missed by 2.44 m the same way. The register holds it. |

Voids on the way: r1502 (watchdog), r1507 and r1508 (real-time factor
0.80 and 0.82 under the bag's load); r1492 and r1493 not flown.

### Stage 1: Smoke In The Simulator (Done)

Done on 2026-10-14 (specification A12, A13; the measurements in
[`obstacle_mapping.md`](obstacle_mapping.md), "Smoke In The Simulator", the
tool `tools/smoke_rig.py`). Gazebo's `ParticleEmitter` did not serve: its
particles are unlit, so a camera sees them in the dark and the light's place
does not matter to them; a depth sensor stops on the first one by a fixed
chance whatever the path, and `particle_scatter_ratio` does not set that
chance; the evaluation's depth camera scatters too; `<scene><fog>` acts on no
sensor; the thermal camera never sees them. Smoke is therefore a model, one
field per smoky place that every sensor reads through a relay beside the
flight: the pair by single scattering of the carried light, the time-of-flight
ring and the lidar by the lidar equation (`SMOKE_ZONES`; the places are
drawn in a recording's world half, never in RViz, since 2026-10-18). On the way the cameras' noise was found a tenth of a level where
item 17 stage 1 had meant 2.5, and set to a small sensor's shot noise, about
one (A12).

What the vehicle meets: a plume is silence to the pair, not a surface (a wall
5 m away is lost behind about one optical depth, smoke is never matched);
the lidar sees through 0.3 per metre and returns from the smoke's face from
0.5; a time-of-flight unit sees smoke only round itself, from 1 per metre;
the carried light set apart from the pair lowers the veil and does not give
the wall back; the camera estimator tracks half its features in a plume and,
flying 11 m through 3 m of smoke, ends 0.1 to 2.2 m off (3.6 m at the worst),
through 7 m of it up to 4.6 m.

The question as it stood: Gazebo already carries the tool, built for this
purpose, the `ParticleEmitter` system of the DARPA SubT virtual track, and its
`particle_scatter_ratio` sets how the particles reach each sensor; the
vehicle's own light in smoke, which the location's darkness makes the only
light, scatters straight back into the cameras, and whether that helps or
harms, and a light set apart from the pair as the remedy, were the first
measurements.

### Stage 2: Detecting Smoke (Done)

**Measured and built on 2026-10-15** (specification K38). On the rig the
ring inside smoke of 1/m returns from every zone at 0.05 m with 0.012 of a
surface's intensity, and nothing from a plume ahead until it is inside
(the lidar returns from it at 0.3/m already); the pair matches nothing
through 0.3/m and more. A zone returning under half a surface's intensity
is smoke: its rays are fail evidence, and the share of smoky zones is
published. The pair-against-ring signature has nothing to
read in the simulator; no particle counter is mounted.

**The smoke face, built on 2026-10-19 and flown to 2026-10-24**
(specification K44, F19; the owner's model of 2026-10-18: dense smoke is an
obstacle the vehicle sees and never enters). The pair is silent on a dense
plume under the carried light, and that silence is lit (raw grey 20 or more
against 0 to 10 for shadow and the dark, F13); but so is the lit untextured
floor of a hall and the veil of thin smoke, and no look of the region (its
rim's scatter or trend, the chance matches through it) tells them apart
(r1822 to r1937, 1 472 laid regions judged against the truth). What tells
them apart is the motion: the plume is the frame's largest lit rimmed region
of 15 000 cells or more in its central band, matched through at a quarter
percent at most, whose rim depth in the central rows falls by 0.3 m or more
per metre of the vehicle's travel while its size grows by 0.3 of itself (or
0.1 with the depth falling 0.8) over 1.2 m, the vehicle neither climbing
nor sinking by more than four tenths of that travel; the veil keeps its
distance and its size, the floor comes nearer only as the vehicle sinks.
Its rays enter the memory observed unobservable from 1.5 m before the face
(the halo that blinds the pair) to 1.5 m beyond, and the motion is bounded
1.5 m before it, a bound fallen to nought being a stop (r2047 read it as
none and flew 0.9 m into the box); the ring's silence through lit silence
is not read as free. The lamp reaches a dense face from 3 m only, and the
smoke's churn can carry the halo 9 m out, where the candidate's depth
reads 1.4 to 2 m from 10 m on and never falls (r2045): so the plume is
laid as well, at once, when the pair's reach (the farthest metre of the
frame with hits in it and the one before) has fallen to 4 m or under while
a lit silence of half the frame fills it; the thin hall's dark frames keep
hits at 5 to 8 m, the plume's halo none beyond 2 to 4 (on no status line
of nine ordinary flights, on every blocked approach at 6.2 to 7.9 m from
the box). The acceptance on the final rules, 71d03da5: the blocked
corridor 5 of 5 (r2049 to r2053: the plume laid 1.8 to 3.9 m before the
face, the vehicle turned 1.2 to 3.2 m before it, came home on the light's
charge 0.3 to 0.5 m from the start, phantoms 0.3 to 0.7 percent of the
hall's occupied), the ordinary flight 5 of 5 (r2054 to r2058, 1.23 to 1.37
m/s, B 0.4 to 1.6 m, no entry into the halls' plumes, phantoms 0.3 to 1.9
percent; one to four false lays of a frame each in the thin halls, 0.4 to
4.8 s of hover a flight), the clear location 5 of 5 (r2061 to r2065, 1.40
to 1.51 m/s, B 0.5 to 1.5 m; a lit wall laid for a frame or a second in
two flights at no cost in hover, nothing in three) and the lidar 5 of 5
(r1983 to r1987, 2.23 to 2.38 m/s; the stereo node does not run on the
lidar set, which the last two rules do not touch). Before those two rules
the blocked corridor was 5 of 5 on e549fd41 (r1961 to r1965) and on
02dd2679 (r1996 to r2000) and 7 of 10 on 18fff7af (r2033 came home late
and the light ran out with the planner at no route; r2044 and r2045 had
the plume laid once or not at all on the approach and crept into its halo
at the end of the search, blind, and K19 landed them), the ordinary flight
5 of 5 on 09f68f22 (r2003 to r2010, 1.28 to 1.44 m/s). What stays open: a
plume's marks are lifted by the chance matches through its halo (I2), so a
vehicle creeping back into a laid plume has the halo's reach alone to lay
by, from 1.8 m before the face; the rules of the motion that keep the thin
hall's veil and the lit floor out (the growth, the climb) refuse some
approaches to the real plume (r2015, r2031, r2045), which the reach then
lays with 1.2 m to spare at 1.8 m/s. Since 2026-10-24 the face is off unless
asked for (`smoke_face`, `SMOKE_FACE=true`; the owner's rule): the clear
ordinary flight carries no smoke detection. Its cost there, measured on
d979c92d: five clear flights with it off 1.343 to 1.456 m/s (mean 1.417, B
0.58 to 1.30 m; r2066 to r2070), five with it on 1.330 to 1.522 (mean 1.432, B
0.73 to 1.64 m; r2071 to r2073, r2076, r2079), no false lay in either group and
the depth node at 2.2 to 2.4 cores in both: nothing measurable. The standing
of the stereo detector, as v0.6.0 states it: a detector of smoke itself was
not reached on the pair (the scattered light of a dense face under the lamp
does not separate from a lit blank surface or the thin veil in the frame);
what stands detects the pair's lit silence near the vehicle, passes this
location's acceptance, reads a close lit wall as a plume now and then, has
the lamp's 3 m of reach and this location's thresholds, and is not a smoke
sensor. The lidar's detection (K37) is the sensor's own and holds anywhere.
Its limits: a plume of 2 to 3 m at
1/m (optical depth 2 to 3) the pair matches through at 2 to 6 percent is
laid only from 1.2 m, and the vehicle grazed one by 0.3 m creeping (r1966)
and one by 0.12 m spinning in place (r2002); a false laid region in a thin
hall's narrow place still closes the way (r1953, r1971, r2002, each
repaired by a rule of the motion). The confirmation is replayed offline on
every frame's logged candidate (`tools/plume_replay.py`), the laid regions
judged against the truth (`tools/smoke_marks_truth.py`), the acceptance
flown by `tools/smoke_series.sh`.


Free only where smoke fills the frame. Item 17 stage 0 already turns the
contract's forward range into a measurement, and smoke all round is one more
way that range collapses: the vehicle slows and stops without a classifier.
A plume in a part of the frame does not collapse it, and is stage 0b's. Two signatures separate smoke from a
wall where that matters: the time-of-flight zones report signal rate and
ambient per zone, and smoke is a low signal spread over every zone at short
range in every direction, which no wall is; and a surface the pair sees that
the time-of-flight ring does not, or that moves, is not a surface. An optical
particle counter of the Sensirion SPS30 class — about 25 USD, grams — is the
independent channel, and it is compared against the free ones before it is
mounted.

### Stage 3: A Thermal Channel (Done)

**Measured and settled on 2026-10-15** (specification K39, the rig's
thermal pair of the Boson+ 640 class): thermal stereo matched nothing with
the wall 3.7 m away and 0.46 of the frame at 7.7 m, every match on the
wall's edge against the floor and none within a voxel of the truth, clear or
through 1/m of smoke alike. The world's surfaces carry one temperature each,
so the band has no texture; the result is conditional on a texture the
simulator does not model, as the stage foresaw. The vehicle carries one core
of the Lepton 3.5 class as a detector (`models/stereo_tof_v1`, 160 x 120 at
9 Hz, relayed as the pair's frames are), and the depth node reports the
share of its pixels 5 K warmer than the frame. The ladder of cheapening is
not flown: there is no stereo to cheapen. The share is published and read by
no decision: the location has no hot source for it to find. On 2026-10-17
the owner took the core off the vehicle (F4, R6: a part that decides nothing
earns no place on a vehicle made in numbers); the measurement stands, and
item 32 brings the core back with a reading and a rule of its own.


Longwave infrared (8 to 14 µm) is the one passive sensor that sees through
smoke: the wavelength is far larger than the particles and there is little
scattering. It is why firefighters carry it, and the simulator models it: the
thermal camera is the sensor type the particle emitter does not touch.

**Price is not a criterion of the exploration, and it is a criterion of the
accepted build.** Both halves were decided by the project owner on
2026-09-23. The first follows from the cost section below: the thermal
channel is an addition to either sensor set and competes with nothing, so the
comparison that made price matter in item 17 does not exist here, and the
stage takes the best and most suitable core first to learn what the problem
needs — if the best cannot make smoke workable, no cheaper core will, and a
cheaper core is a harder problem taken up afterwards, not a simplification
lost. In the simulator that costs nothing: a thermal camera is a resolution,
a rate and a field, so the best core and the cheapest fly in the same series
and the downgrade is measured beside the target rather than deferred.

The second half is why the exploration is not the target. The simulated
vehicle stands for an industrial prototype with a bill of materials, and a
build nobody would assemble proves nothing about the product: a pair of
Boson 640 cores is 7 100 USD on an airframe whose whole sensor set is 80 to
170. The item therefore completes on a core of a class someone would mount,
and every result records what in it rests on the resolution and the rate, so
that the distance between the best core and the accepted one is a measured
loss and not a redesign.

The role, and it is the ambitious one because price no longer argues
against it: **thermal stereo, a pair of the best cores, for metric depth
through smoke.** That is the only role that returns flight through a plume
rather than an informed stop, because it is the only one that gives the
braking contract a measured range. It is its own hard problem — the band
carries little texture, matchers built for visible light do poorly on it,
and the cheap cores run at 9 Hz — and the stage measures whether it works
before anything is built on it. The detector role is what remains if it does
not: one core, no depth, answering whether there is a surface or a body
behind the smoke and whether what the pair sees is smoke or a wall.

**The core the exploration starts from: a synchronised pair of Teledyne
FLIR Boson+ 640** — 640 x 512 at a 12 µm pitch, NETD under 20 mK, 60 Hz, an
external frame-sync input, controllable flat-field correction, and the widest
lens of the family, about 95 degrees horizontal, on the 0.20 m baseline the
visible pair uses. About 7 000 to 8 000 USD the pair. Nothing above it is
worth the exploration: a cooled mid-wave camera is better in noise and speed
but carries a Stirling cooler — hundreds of grams, tens of watts, from
20 000 USD — and is not a drone even for an experiment, and its advantage
does not reproduce in the simulator; the 1280 x 1024 uncooled cores that
exist add pixels where the bottleneck is not, since 640 x 512 is already
forty times fewer pixels than the visible pair and the limit is the texture
of the band. In the simulator the Boson+ 640 is a bound on the parameters,
tied to a device that exists — 640 x 512, 60 Hz, 95 degrees, 20 mK of noise —
so that the exploration does not drift into a sensor nobody makes.

**Four properties of every microbolometer decide suitability more than the
module does**, and three of them reach the braking contract:

- **The shutter.** A microbolometer closes a shutter for its flat-field
  correction, for hundreds of milliseconds every tens of seconds or on a
  drift of its own temperature, and delivers no frame meanwhile. To this
  stack that is a hole in the evidence age — the constant that item 17
  stage 0 turns into a measurement — so any core in the speed path must
  expose control of its correction, to schedule it into a hover, and the
  measured age must cover the gap. The FLIR cores expose it; the Chinese
  cores vary. This is a selection criterion, not a detail.
- **Texture in the band**, the chief risk of the stereo role, and
  independent of the module. Longwave infrared sees differences of
  temperature and emissivity; a corridor of evenly warmed concrete is smooth
  in the band however cracked and stained it is to the eye, and no
  resolution repairs that. It has a consequence for the simulator that is
  written here so that it is not forgotten: Gazebo's thermal camera renders
  the temperature of visuals that carry one, the imported SubT world almost
  certainly carries none, and so the materialization variant of stage 1 will
  have to tag its surfaces with a temperature the way item 17's variants
  change their materials. The thermal texture is then **ours to choose**, and
  the answer "does thermal stereo work" is conditional on what we chose. The
  simulator cannot say how much thermal texture a real corridor has; the
  literature and a core in hand can. The first action of the stage is that
  check of the world's thermal model, and every stereo result of the stage is
  labelled as conditional on the assumed texture.
- **Frame synchronisation.** Stereo on a moving vehicle needs synchronous
  frames. Boson has a sync input, Lepton 3.x a VSYNC line, the Chinese OEM
  cores usually one of the two, the Chinese consumer USB modules none. The
  detector role does not care.
- **Field of view.** The visible pair covers 120 degrees; a Lepton 57, the
  Chinese cores about 56, a Boson with its widest lens about 95. A narrower
  field shrinks the contract's faced zone, so more of the motion becomes
  unfaced and answers to memory; the gaze policy compensates in part, and the
  cost is measured.

The thermal time constant of a bolometer, about 10 ms, is not a criterion:
at 2.45 m/s and a yaw rate of 80 degrees a second it is two to four pixels of
blur on a 640 core.

**The modules, judged against the two roles and the two phases:**

| Module | Detector | Stereo, exploration in the simulator | Accepted build | Verdict |
|---|---|---|---|---|
| FLIR Lepton 3.5 | the natural choice: 164 USD, a gram, 150 mW | the lowest point of the curve | yes, as a detector | fits, as a detector |
| FLIR Boson 320 | more than the role needs | the middle point | no | simulator only |
| FLIR Boson+ 640 | more than the role needs | the top point, the core above | no | simulator only |
| FLIR Hadron 640R | no | no | no | excluded |
| Chinese 256 x 192 (InfiRay class) | yes, and better than a Lepton: 2.6 times the pixels, 25 Hz | marginal | yes, as a detector | fits, as a detector |
| Chinese 640 x 512 OEM | more than the role needs | yes | **the one stereo candidate**, on a quote and a sync line | fits, conditionally |

The Lepton is not a stereo core: 160 x 120 is sixty-four times fewer pixels
than the visible pair, and the depth would be sparse and noisy — though its
9 Hz is not what disqualifies it, since the visible pair flies at 7.5. The
Hadron is the Boson 640 with a 64-megapixel visible camera in the same
housing: the visible half duplicates the pair, the pixels are useless to
this pipeline, radiometry adds nothing to geometry, and two of them are
8 000 USD. The Chinese 256 x 192 modules are consumer USB devices whose
drivers and software are a lottery and which carry no sync between two of
them, which the detector does not need and stereo does. The Chinese
640 x 512 OEM cores are the only path to thermal stereo in a build someone
would assemble — 1 000 to 1 600 USD the pair, the same order as a lidar, and
nothing below that exists — on two conditions: a quote that lands in the
lower half of the range, and a frame-sync line, which OEM cores usually
carry.

**The ladder of cheapening.** Each step changes one variable, so that the
loss is attributed to it and not to "worse"; the ladder is also the ablation
of the stereo role.

| Step | Core | What it isolates | The pair, USD |
|---|---|---|---|
| 0 | Boson+ 640, 60 Hz, 95 degrees, synced | the reference | 7 000 to 8 000 |
| 1 | the same core, the 9 Hz variant | frame rate | about 5 000 to 6 000 |
| 2 | Boson 320, the same lens family | resolution | about 3 100 |
| 3 | Chinese 640 x 512 OEM | the core itself: noise, sync, correction control, software | 1 000 to 1 600 |
| 4 | Chinese 256 x 192 | resolution and synchronisation together | about 600 |
| 5 | one core: Lepton 3.5 or Chinese 256 x 192 | the role: stereo becomes a detector | 164 to 300 |
| 6 | no thermal core | the floor: stage 2 alone, the ladder without seeing behind the plume | 0 |

Steps 1 and 2 answer what thermal stereo actually needs, rate or pixels.
Step 3 is the accepted build's target point: on paper the same specification
as step 0, in the hand a different noise, a different sync, a different
correction control and different software, and it is where thermal stereo in
a plausible build is decided. Step 4 is where stereo most likely dies. Step 5
is the change of role, and still better than nothing. Step 6 is what the
item gives without a thermal core at all.

The simulator varies **resolution, rate, field and noise**, so steps 0, 1,
2, 4 and 5 fly in one series as parameters. It does not vary the reliability
of a sync line, the control of the correction or the quality of a driver —
what actually separates step 3 from step 0 — and those are learned only with
a core in hand. In the simulator step 3 is therefore step 0 with 40 to 50 mK
of noise, and it is recorded as that assumption and not as a result.

Prices, single units, 2026, for the record and for the day hardware is
scheduled, not as an input to the exploration:

| Module | Resolution | USD |
|---|---|---|
| FLIR Lepton 3.5 | 160 x 120, 57 degrees, about 9 Hz | 164 |
| FLIR Boson 320 | 320 x 256 | 1 539 without a lens, up to 2 549 |
| FLIR Boson 640 | 640 x 512 | 3 558 |
| FLIR Hadron 640R, thermal beside visible | 640 x 512 | 3 992 to 4 330 |
| Chinese cores (InfiRay class), 256 x 192 | | about 300 as finished goods |
| Chinese cores, 640 x 512 | | roughly 400 to 1 700, OEM quotes not published |

### Stage 4: What The Vehicle Does (Withdrawn)

**Withdrawn on 2026-10-18** (the owner; specification K40): the vehicle has
no rung, hold or return of its own for smoke. It has no notion of a closed
way, only of free space, in which it lays its route; smoke is a measurement
that makes space not free (K37, K38), the way round a plume is the planner's,
and a goal is given up by the proof of item 19 alone, never for the smoke
itself. A count of plumes was a latch on the vehicle's history (I3). On the
stereo set the proof cannot close a corridor a plume fills, so the blocked
scenario is met on the lidar alone; a stereo vehicle in a plume is a blind one
(K12, K19). What was built is kept below as it was written.

**Built on 2026-10-15** (specification K40; flown in this item's
acceptance): a vehicle in a plume (blind with half the ring smoky, or
blind and dead reckoning under a light it judges reliable: at a plume's
edge the ring returns smoke from a few zones only, r1534) backs out on
dead reckoning along its heading through K19's hold, holds 30 s
where it sees again after the first plume and takes its goal back, and
gives the goal up for the start after a second (r1532 landed in the smoke
before any retreat; r1533 backed out twice and wandered 800 s, item 19's
proof exhausting its budget through the unknown beyond the plume). A
plume's marks are fail evidence lifted when seen through.

The ladder of item 17 stage 5, with the rung that item added between holding
and landing: **retreat along the flown path**. The path just flown is in
memory as observed and free, and for smoke as for darkness a vehicle that
backs out to where it could see is better placed than one that lands where it
cannot. Through dense smoke the visible cameras do not fly, and this item does not
try. What the thermal channel changes depends on which role stage 3
delivers: thermal stereo hands the braking contract a measured range through
the plume and the vehicle flies what that range admits, as it does in the
dark on any other sensor; a detector alone makes the stop an informed one,
with a retreat or a landing chosen on what is actually behind the plume.

With the fail evidence (item 17 stage 8, stage 0 here) the plume is a measured prohibition, and routing
around it is legitimate — not as a cost on free space, which stays
forbidden, but as the planner's ordinary answer to a closed region. The
sequence is then: the vehicle approaches, the range collapses at the plume's
edge, the region behind the edge is written unobservable, and the planner
replaces the route around it if one exists. If none exists the ladder runs,
and when the ladder is spent and the goal has been proven unreachable in
item 19's sense, the general return home of item 19 applies — a policy of
the mission, not of this item.
Two rules close the loop that the ladder alone leaves open. **After a
retreat the vehicle holds where it can see for a stated time** — the plume
is transient and expected to move — and if the range ahead has not returned
by then, it gives the goal up and flies home while it still has a position
source (when the way is proven closed, or on the camera profile when the
light's battery holds only the way back, item 17 stage 5), and it lands there, in sight, only when the start too is
proven unreachable; that is a rule of time on the vehicle's own state, not a
prohibition of space, and it is the same time the light of item 17 stage 5
is given to return. And the
closed region must not close its corridor for the rest of the flight once
the plume has drifted out of view. With the memory's decay by time switched
off (specification K10) nothing fades by age, and a place the planner will
not route into is a place the vehicle never looks at again. So a mark of
unobservability is transient in item 21's sense and carries its own rule,
settled in this stage by measurement: it lifts when the vehicle sees through
the place, and a mark not confirmed for a stated time returns to unknown,
which sends the vehicle to look again; the sensor then either sees through
or restores the mark. That re-approach is a probe bounded by the stated
time, not an oscillation, and the time applies to these marks alone, never
to what is static.

### What The Additions Cost, And Against What

The rule of item 17 — the additions must not approach the price of a 3D
lidar — does not apply here, and the reason is worth writing down. That rule
compares a substitute against what it replaces: the stereo set with its
flood and its ring against a lidar. Everything in this item is an addition on
top of either set. Smoke scatters a lidar's 905 or 1550 nm as it scatters a
time-of-flight pulse, and a thermal core costs the same 164 or 3 558 USD
whichever sensor it sits beside. So there is no comparative bar: each
addition is judged on whether it earns its place, charged once to both
profiles. What remains is the bar every addition of this project answers to,
that the vehicle stays a build someone would assemble; stage 3 explores at
the best core and completes on a plausible one.

One asymmetry keeps the separation from being perfectly clean. A lidar gets
part of its smoke robustness for free: it is active, so it needs no contrast,
and most 3D lidars carry multi-echo returns and per-return intensity, where
the last return passes thin smoke and a weak return is an aerosol and not a
wall. The stereo pair has none of that, and thin smoke that a lidar filters
already kills its contrast. The camera set's smoke addition therefore does
more work, and in the substitution comparison of item 17 it is the difference
between the two additions that is charged, not the whole.

### Measurement And Completion

Measure, per flight and per profile: the particle density along the path;
depth coverage and error against evaluation-only truth in and out of the
plume; the time-of-flight signal rates; the contract's forward range and the
speed it admits; the number and size of occupied voxels that were never true
occupancy, and how long each survived; route replacements caused by them;
the rung of the ladder reached and when; the minimum distance to true
occupancy; and physical collisions.

This item is complete when stage 0b's panel flights have passed;
when stage 0 has landed and both acceptance series
have been re-flown on it, with the route stability and the speed it costs
stated; when, **on the camera profile and on the lidar profile alike**,
five flights through the smoky location reach the goal in truth or retreat
and land without a collision, with no phantom occupancy surviving the
flight longer than the time stage 4 states for a mark of unobservability; and when, on both profiles, five flights of the
blocking scenario return to the start in truth without a collision, the
goal given up by item 19's proof (`trigger=topological`), which closes
item 24. Accepting on one profile would prove the
addition only on the set where it has the most to do and say nothing about
the set where it should be least needed.

**Accepted on 2026-10-16** (the vehicle's code of 76367bee, the documents
on top of it; the series driver and its tables in `log/tools/part6/`, the
journal in `log/tools/journal/goal_journal_smoke_light.md`). Every flight
below is on both sensor sets, one at a time, each counted only at a
real-time factor the host sustained (A7, A8; K25 where it says 0.8):

**The stereo set's groups flown again on 2026-10-17**, twice: on e9d26309
with the estimator's heading repaired (K28: clear r1688 to r1692 0.96 to
1.52 m from B at 1.31 to 1.49 m/s; smoky location r1693 to r1697 0.67 to
1.82 m; blocked corridor r1698 to r1702 home within 0.32 to 0.52 m) and on
7bc3941b with the pair's principal point at the pixel centres as well (K33:
the clear flight r1710 to r1714 ended 0.79 to 1.11 m from B at 1.38 to
1.46 m/s; the smoky location r1715 to r1719 0.77 to 1.57 m at 1.35 to
1.46 m/s; the blocked corridor r1720 and r1722 to r1725 home within 0.31 to
0.38 m by the ladder (`trigger=smoke`), 2 to 6 dead-reckoning episodes;
r1721 voided by the harness). No contact in any. The lidar's groups stand
as flown on 76367bee: both repairs touch the stereo set alone.

- **The smoky location** (`sim-urban-smoke-headless`, four plumes of 1/m,
  two of them in the start hall): the stereo set reached B in truth in
  r1653, r1654, r1655 and r1657 (0.84 to 1.79 m, at a real-time factor of
  0.8: 1.35 to 1.41 m/s of simulation) and in r1623 (1.22 m, at 1.0: 1.18
  m/s, the host at its limit); r1630 reached it 2.51 m off in truth, the
  estimator's drift of `technical_debt.md`. The lidar reached B in r1631 to
  r1635 (0.44 to 0.75 m) at 2.72, 2.15, 2.10, 2.36 and 2.20 m/s. No contact
  in any of them; the ring returns smoke only inside a plume (K38), the
  lidar sees a plume's face from 20 m (A13) and marks it (K37), and the
  plumes beside the route are flown round.
- **The blocking scenario** (`sim-urban-smoke-blocked-headless`, 3/m across
  the north corridor): the lidar gave the goal up by item 19's proof and
  came home in r1616 to r1620 (0.19 to 0.51 m from the start in truth,
  `trigger=topological`, within about 110 s of the plume's face); the
  stereo set by the ladder in smoke (K40, `trigger=smoke`; withdrawn on
  2026-10-18) in r1612 to
  r1615 and r1656 (0.30 to 0.42 m, 2 to 10 dead-reckoning episodes each).
  No contact. This closes item 24 (below).
- **The ordinary flight, re-flown on the final code** (the memory's K42 and
  the proof's K16 changed after part 4): the stereo set r1643 to r1647
  (0.92 to 1.56 m, 1.21 to 1.31 m/s), the lidar r1648 to r1652 (0.18 to
  0.55 m, 1.81 to 2.59 m/s, two of five under 2.4 as in part 4's base
  r1524 to r1528). No contact.

What the acceptance measured and what it did not: the speed in smoke is
recorded, not required here (item 23 sets the requirement under smoke); the
phantom occupancy inside a plume is the plume's own marks (K37, K38), lifted
when seen through (K10), and the ordinary memory holds no occupancy the
truth does not on the plain flights (`tools/phantom_blocks.py`: r1622 48
cells named, no phantom); the depth coverage and the thermal channel were
measured on the rig (stages 2 and 3), not per flight.

### 19. A Goal Proven Unreachable: Return Home (Completed)

Shipped in [v0.5.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.5.0) on 2026-10-10; closed on 2026-09-27 on bf92e952. When its goal is
proven unreachable, the vehicle gives it up and flies home: the mission monitor replaces the goal with the start through the
objective channel by which any goal enters the navigation in flight, and the
arrival at the start is a goal's arrival like any other (the 2.0 m capture
radius and the hold, no landing). The navigation did not change by a line
for it. The contracts are in `goal_reachability_proof_3d.hpp` and
`mission_monitor_node.cpp`, the check's lines in [`testing.md`](testing.md),
the flight in [`scenarios.md`](scenarios.md).

Built, each decision the smallest change found:

- **The proof** (`proveGoalUnreachable3D`, the core library, unit-tested) is
  a flood of the memory the navigation publishes, which the monitor decodes
  from the same snapshot and delta words the planner reads, from the vehicle
  through every voxel that is not occupied, unknown included, the grid's edge
  counting as unknown. It runs every 10 s on the monitor's own thread within a
  voxel budget that leaves it undecided, and it never reads the planner (r596
  stood 106 s without a route in an open world). It proves the goal
  unreachable on a component that holds no goal and touches no unknown, and
  the log line `GOAL_UNREACHABLE` carries its verdict and the moment. With no
  decay in the memory a closure holds for the rest of the flight; the decay
  and re-probe clause is item 17 stage 8's.
- **The position source** is the autopilot's position, valid and under a
  second old; without it nothing is substituted (`GOAL_UNREACHABLE_HELD`).
- **The substitution** publishes a `NavigationObjective` at the start with the
  next mission epoch; the planning tick rebases its waypoint sequence to the
  objective's goal, so the start is captured and acknowledged as any goal is,
  and the mission ends `goal_unreachable_returned`.
- **The injection** is the goal alone: (200, 100, 10) m, behind the outer
  walls of Urban Circuit Practice 01, recorded in the manifest
  (`MISSION_GOAL_UNREACHABLE`, `TRUTH_OCCUPANCY_3D_PATH`). The check floods the
  location's 0.5 m truth grid from the start and fails a flight whose start
  reaches the goal; a return counts only in an injected flight, and in every
  other flight a `GOAL_UNREACHABLE` fails it.

Found by the flights and repaired on the way:

- The planner accepted paths whose segments cleared whole while the
  activation refused them cut into the route sampler's 0.5 m pieces, and the
  return stood in a livelock (r669, r681, r685; 101 of 112 000 synthetic
  segments beside a plate flip between the two answers). The planner prices
  and accepts a segment in those pieces, the goal's connector included, and
  the geometry optimizer falls back to the canonical route when a shortcut
  fails in pieces (146c6393, c24cace4, 289583e2).
- While no route was held, an update's occupied changes reached the lattice's
  edge cache only after the feasibility search: the search validated its
  chains through edges the update had closed, extracted them, had them refused
  and dropped the labels behind them, update after update (r718: 1.09 million
  labels dropped, ten minutes without a route home 0.4 m from one). The test
  of a changed cell against an edge also missed a tenth of the cells an
  upright body passes on a climbing edge. Both repaired (bf92e952).
- An autopilot position reset beyond 0.33 m closed the navigation for good;
  r699 stood ten minutes six metres from its start after a 1.02 m reset. A
  reset up to 3 m is flown on (d71a5c6f, item 17 stage 6).
- P4 (130e484a) left r675 480 s without a horizon at contact: reverted
  (e81ae737), in the register.
- **The register's L1.** The doubled path measured the odometry's drift for
  the first time: 0.40 to 4.10 m at the end of 854 to 1467 m (eighteen camera
  flights), and r689 flew into the launch platform with the estimate 4.07 m
  off. Repaired inside this item by relocalization against the estimator's own
  long-lived map (6fa53f6d to 3f965181, [`localization.md`](localization.md)):
  0.20 to 0.68 m at the end of the same path. A first pass drifts as before.

Acceptance on bf92e952, each flight inspected before the next. The proof
never closed the vehicle's component in flight: at every check it touched the
grid's edge, since unknown lies above the flight band and in every corner not
yet looked at, so the topological proof is verified by its unit tests alone.
The goal was given up in every flight by the time-bound return the mission
monitor still carries from the implementation; the vehicle was never meant
to have a time limit, and item 17 stage 5 removes it for a return on the
light's battery, on the camera profile only.

| Goal outside the location | Flights | Given up at, s of simulation (flown, m) | Return, s | True position from the start, m | Estimator at the end, m |
|---|---|---|---|---|---|
| Stereo set, the defaults | r721, r722, r724, r725, r726 | 249 / 246 / 265 / 270 / 282 (456 / 434 / 508 / 456 / 504) | 417 / 366 / 433 / 325 / 282 | 1.06 / 0.65 / 0.40 / 0.65 / 0.59 | 0.68 / 0.22 / 0.20 / 0.34 / 0.21 |
| 3D lidar | r727 to r731 | 298 / 299 / 299 / 299 / 298 (687 / 704 / 694 / 666 / 681) | 53 / 37 / 52 / 57 / 43 | 0.52 / 0.26 / 0.64 / 0.42 / 0.66 | 0.26 / 0.17 / 0.30 / 0.15 / 0.25 |

| Ordinary series | Flights | Mean flight speed, m/s | True position from the goal, m |
|---|---|---|---|
| Stereo set, the defaults | r732 to r736 | 1.88 / 1.80 / 1.76 / 1.94 / 1.84, mean 1.84 (1.79 on 173155d6) | 1.14 / 1.63 / 1.42 / 0.70 / 0.64 |
| 3D lidar | r737 to r741 | 2.67 / 2.70 / 2.56 / 2.51 / 2.44, mean 2.58 (2.67 on 173155d6) | 0.89 / 0.19 / 0.58 / 0.24 / 0.74 |

No crash, no contact and no failing line in the twenty; no return in any
ordinary flight. The estimator and the host held their budget: on the camera
set 4.93 / 5.78 onboard cores at p50 / p95 against 4.82 / 5.67, 969 against
938 MiB, a frame 53 against 54 ms and the tick 21.3 / 28.5 against 21.8 /
29.7 ms; on the lidar 3.71 / 4.65 cores against 3.55 / 4.36 (the estimator
0.50 / 0.85 against 0.44 / 0.77) and the tick 23.5 / 31.7 against 24.1 /
34.5 ms. Two camera flights of the injected series, r720 and r723, were
voided and flown again: another task's disk writes froze the host for 3.7
and 7.3 s, the estimator took IMU holes of 1.9 and 3.6 s, diverged, and both
vehicles crashed after the autopilot reset by 26.6 and 6.0 m. That the
estimator does not survive such a hole is in the register. The return was
also the mission's first flight in the other direction and with another goal
(the register's N3); other starts and goals stay a series of their own.


**Addendum of 2026-09-30 (roadmap item 17).** What item 19 left unproven is
now tested, and the return has changed shape:

- **The time-bound return is gone** (0e09f0f6, I8, A8): nothing of the
  vehicle reads the run's window. A return has three triggers, each logged
  with its moment in `GOAL_UNREACHABLE`: the proof (`topological`), the
  carried light's battery (`battery`, the stereo set only, K11) and the light
  judged unreliable from the frames (`unreliable_light`, K12).
- **How the proof closes** (2642b48c, b3160689, 2f951ba3, K16). The flood
  runs within the space the planner flies in, the memory grid's box and the
  flight envelope's band of heights, with the goal clamped as the planner
  clamps it, under a budget of two million voxels; a second flood starts at
  the goal through the voxels the body fits, and a goal whose flood ends a
  metre short of the vehicle is unreachable; a proof substitutes the goal
  once it has stood 30 s, one confirmation's decay. After a return the same
  proof runs to the start (`START_UNREACHABLE_HELD`, `START_REACHABLE_AGAIN`)
  and the vehicle holds where it is by the planner's own rule. Twelve unit
  tests hold the sieve, the body's fit, the band, the clamp, a shut start and
  the grid's edge; the branch without a position source
  (`GOAL_UNREACHABLE_HELD`) is `returnHomePositionSourceFresh` and its test.
  A closure the size of the location is out of the proof's reach, because
  the memory forgets what the vehicle stops looking at (F15): measured on a
  full snapshot of r805's memory, the flood leaks out of the location even
  with the free space eroded by 0.75 m, while in truth the start's component
  is 31 186 m^3 and closed. The lidar vehicle, which carries no light
  battery, therefore explores for a goal outside the location without end,
  and its return by the proof waits for the owner's decision
  ([`technical_debt.md`](technical_debt.md)). In the zone over B the goal's
  dark is marked a ray apart and the goal region leaks round the frustum
  (r816): the return there is the light's judgment, not the proof's.
- **The way home is the way out** (6d7af22d, K20): the substituted goal is
  a point of the trail the vehicle flew, 10 m back (25 m until 2026-10-15,
  when r1538's return was routed through the plume it had backed out of to
  a point 28 m along the trail), moved on as it is neared, each in its own
  mission epoch, and the start at the end.
- **Flown and inspected on 6e7ea775** (the tables of item 17): the goal
  outside the location on the stereo set, given up by the battery after 122
  to 193 s and 204 to 347 m of exploration and returned in truth 0.33 to
  0.62 m from the start; the zone over B, five returns by the light's
  judgment 0.62 to 0.82 m from the start, the dark core never entered; the
  severe failure, five returns 0.44 to 1.58 m from the start; the low
  battery at launch, five returns 0.38 to 0.63 m from the start, B given up
  20 m in. The return scenario's light lasts 720 s, the owner's rule of
  2026-09-30: a test of the return does not fly for an hour. The mission
  check floods the truth grid within the flight space for every injected
  goal.

**Repaired after** (the technical-debt goal, 2026-10-10 to 13): the way home
moves its goal along the trail within one mission epoch, which the route
lifecycle replans (K20): one mission epoch on each of the sixteen returns of the final series (light-failure and low-battery, r1355 to r1364 on fba5bead, r1397, r1402 to r1405, r1407 on bc7c16a9), the longest stand 0 to 3.5 s; before, r1225 took nine epochs and seven revocations. The camera estimator
starts again in flight after a hole in its IMU stream (K28; the entry this
item's r720 and r723 left): five flights with holes of 2 and 4 s on fba5bead and one on the final commit, every check passed, the autopilot reset by at most 0.043 m at a restart.

### 20. Slowed Simulation And Unattended Recording (Completed)

Shipped in [v0.5.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.5.0) on 2026-10-10; closed on 2026-10-05; both final series were flown on
df5a86b8. The simulation can be slowed against the wall clock with the stack
slowed with it, and a recorded flight is a flight like any other. What was
asked for and how it was built is kept below as it was written; this is what
came of it.

**Stage 0, the onboard loop on the simulation clock** (specification K24;
the audit's table is in [`gazebo_simulation.md`](gazebo_simulation.md)).
Twelve wall timers and the monotonic clock in 62 sources were sorted: every
period and freshness watchdog of the single vehicle keeps the node clock
(the two ticks, the planner's heartbeat and its age, the mission monitor's
flood, the obstacle memory's transport period, the ESDF build rate), every
compute budget and measured duration keeps the monotonic clock. At a factor
of 1.0 nothing changed but the timer's grain:

| Series | Stereo set, m/s | True position at B, m | Tick p50, ms | 3D lidar, m/s | True position, m | Tick p50, ms |
|---|---|---|---|---|---|---|
| Base (r983 to r987, r1068 to r1072) | 1.742 to 1.973, mean 1.89 | 0.80 to 1.25 | 21.3 to 22.2 | 2.522 to 3.140, mean 2.70 | 0.33 to 1.07 | 23.9 to 25.1 |
| Stage 0 (666c0068: r1073 to r1077, r1078 to r1082) | 1.844 to 1.987, mean 1.895 | 0.86 to 1.24 | 21.6 to 22.5 | 2.637 to 2.734, mean 2.675 | 0.14 to 0.72 | 23.6 to 24.9 |
| Final (df5a86b8: r1098 to r1102, r1103 to r1107) | 1.822 to 1.939, mean 1.875 | 0.78 to 1.69 | 21.4 to 22.3 | 2.733 to 2.941, mean 2.852 | 0.08 to 0.75 | 23.2 to 25.0 |

Every flight counted by the host's verdict and none touched anything. The
loop runs 37.7 to 39.5 times a simulated second, against 40.6 to 41.6 a wall
second on the wall timer; the register's entry on the 20 ms deadline is
decided on these figures. Each scenario of item 17 was flown once headless on
the stage's commit and passed: the light lost (r1083, landed whole), the
severe failure (r1084, home at 0.68 m), the low battery (r1085, 0.40 m), the
goal outside (r1086, 0.66 m), the long flight under failures (r1087, 1.848
m/s, 1.02 and 0.59 m).

**Stage 1, the factor a parameter of the run** (`REAL_TIME_FACTOR`,
specification K25, [`configuration.md`](configuration.md)). At 0.5 the stereo
set reached B at 0.61 m at 1.948 m/s of simulation with the simulator at
0.50 from the 5th to the 95th percentile and the onboard processes on 2.48
cores at the median against 4.57 at 1.0 (r1088): the load falls with the
factor, which is what four vehicles need. What a slowed flight flatters is
measured: the tick takes 10.8 ms of simulation against 22, runs 47.5 times a
simulated second against 38 to 39.5, 2 percent of the ticks pass 20 ms
against 67 to 71, the observation reaches the tick 168 ms old against 260 to
296, and the planner's 150 ms are 75 ms of flight. So a change is accepted
at 1.0 only and a slowed flight is compared with flights at its own factor.
The heaviest configuration, the stereo pair beside the lidar, flew at 0.5
with its loop slowed with the world for the first time: 2.650 m/s, 0.26 m
from the goal, the simulator at 0.50, 3.23 cores (r1089).

**The recorded flight** (specification A11, A7). Beside the windows the
simulator holds 0.6 and does not hold 0.7 (r1091, r1092), so a recorded
flight asks for 0.6; the host's verdict is read against the factor asked
for, and one it counts is a flight like any other. The first batch's defects
were measured and repaired:

- **The slideshow** in eleven recordings was not the host's performance:
  with the screen blank (the desktop's idle timeout) the desktop presents
  one frame a second, and the Gazebo window, which waited for the display,
  redrew once a second. Reproduced on a test world: 1 redraw a second with
  the screen off, 24 with the wait switched off. The window no longer waits.
- **The green frame on the vehicle** was Gazebo's gizmo of the carried
  light, drawn until the light's first update reached the window: 611 green
  pixels on a test world, none after `<visualize>false</visualize>`.
- **The takeoff unseen**: the Gazebo window loads the scene for some 20 s
  after it opens and draws nothing meanwhile. A recorded flight starts 45 s
  after the simulator.
- **A recording is the whole flight**, never cut, at the flight's own pace:
  each window's frames are re-timed to the simulation clock from the true
  pose record, so a flight at 0.6 plays as long as it flew. The recorder
  refuses a recording whose window stood still, whose half was a slideshow
  while the vehicle moved, whose length is off the flight's by more than a
  second, or that is shorter than a minute. The low-battery flight, home 32
  s after its launch, is recorded at a cruise speed of 0.6 m/s, where the
  same flight lasts 66 s.
- **The host's verdict sees a starved estimator**: the poses' age on their
  way to the autopilot, 64 and 96 ms at the 95th percentile on a quiet host
  and 0.7 to 1.3 s in the two recorded lidar flights that crashed.

One pass over the six scenarios on the stereo set, on df5a86b8, every flight
counted by the verdict (`log/videos/2026-10-05/`):

| Scenario | Run | Mission check | True position, m | Length, s | Different frames a second, world / RViz |
|---|---|---|---|---|---|
| Ordinary flight | r1109 | pass, 1.883 m/s | 1.09 | 232 | 23.2 / 23.8 |
| Long flight under failures | r1121 | pass, 1.962 m/s | 0.96 and 0.82 | 667 | 23.0 / 23.8 |
| The light lost | r1111 | pass, landed whole | | 65 | 22.4 / 23.8 |
| The carried light fails | r1112 | pass, home by the unreliable light | 0.55 | 161 | 21.5 / 23.8 |
| A low battery at launch (cruise 0.6 m/s) | r1120 | pass, home by the battery | 0.29 | 66 | 14.7 / 24.0 |
| A goal outside the location | r1114 | pass, home by the battery | 0.30 | 161 | 22.7 / 24.0 |

The same ordinary flight at 0.6 without the windows: 1.848 m/s, 1.16 m from
the goal, route availability 98.9 percent against 97.7, tick 21.8 ms against
22.7, 2.89 onboard cores against 3.11 (r1108 against r1109).

**Found on the way.** The blind descent was published only while the
autopilot called its position valid; a flight that lost it at the touchdown
stood armed on the platform for six minutes (r1093, repaired, specification
K19). The mission check read the estimators' publication rates per wall
second. And the long flight under failures stands still near B when the
simulator runs below real time, with the windows or without: three of nine
such flights passed (r1110 and r1117 held, r1116 and r1121 passed at 0.6)
against nine of nine at real time; the route's lifecycle finds and certifies
a route and never activates it. It is in the register and is not met at a
factor of 1.0, where a change is accepted.

**Left for item 15**: the cooperative agent, referee, spectator, diagnostics
multiplexer and the truth adapter keep their wall timers until a cooperative
flight can be flown, and the flight of four lidar vehicles at 0.5 is that
item's. Stage 2's camera in the world was not built: the Gazebo window gives
the picture, and its price is paid in wall time since stage 1.


**Type:** simulation infrastructure and one honesty repair of the onboard
loop; no navigation policy.

**Hard prerequisites:** none. Stage 3 depends on nothing but a display
server and is built first (revised on 2026-10-03, below).

**Validation environment:** Urban Circuit Practice 01, the point-to-point
mission. The cooperative-traffic mission is what stages 0 and 1 are for, and
it is flown under item 15, not here: no cooperative flight is flown before
item 15 closes (the owner's rule).

Asked by the project owner on 2026-09-25. The reference workstation holds two
lidar vehicles at real time and not four (item 15), and a demonstration
recording today means a person at the desk with the GUI open for six
minutes. Both have the same answer: let the simulation run slower than the
wall clock on purpose, and let the picture be rendered and written without a
screen. The facts this item rests on were established on 2026-09-25:

- **The simulator's clock rate is a world parameter.** The materialized
  worlds carry `<max_step_size>0.004</max_step_size>` and
  `<real_time_factor>1.0</real_time_factor>`; Gazebo throttles its server to
  the factor, PX4 SITL runs in lockstep and follows, and since item 16
  (`UXRCE_DDS_SYNCT=0`) every autopilot stamp is the simulation clock at any
  factor. The mean flight speed of the second requirement is measured on the
  simulation clock since 2026-09-25, so the check does not care either.
- **Slowing the simulator halves only what runs on the simulation clock.**
  Physics, the GPU lidars, the stereo pair and the depth node (215 percent
  of a core, per frame), the obstacle memory (72 percent, per scan) and the
  autopilot all take half the wall time per simulated second at a factor of
  0.5. The planning tick (`tick_rate_hz`, a wall-clock rate) and the
  offboard tick (`create_wall_timer`, 20 ms) do not: `production_mppi_node`
  at 186 percent of a core costs the same wall second whatever the factor,
  and with four vehicles that is 7.4 of the 8 physical cores before anything
  else runs. Item 15 already records the other half of this fact: at a
  real-time factor of 0.6 the planner takes about 72 ticks per simulated
  second instead of 43, so a slow simulation flies the vehicle with a faster
  computer than it has.
- **The server already renders without a display.** Headless flights run
  `gz sim -s --headless-rendering`; the stereo pair is rendered that way. A
  camera sensor placed in the world for the picture renders the same way and
  its frames carry the simulation stamp, so a recording made from them plays
  at the flight's true speed whatever the factor was.
- **RViz does not.** Its overlays (the memory, the current depth, the
  committed route, the goal) exist only in RViz, which needs a display
  server, and a capture of that display runs on the wall clock.

**Revised on 2026-10-03, by the project owner's decision.** Three things
changed after the item was written:

- **The location is dark.** Since item 17 the only light is the one the
  vehicle carries, and the location's own never comes back (specification
  A10). A light in Gazebo belongs to the scene, not to a camera, so a
  spectator camera in the world sees what the vehicle's lamp lights and
  black around it. The picture that shows a flight is RViz: the memory, the
  route, the goal, the evaluation objects. Stage 3 is therefore the
  recording this item delivers and is built first; stage 2 is the secondary
  picture.
- **What the recording is for.** The demonstrations of item 17's scenarios,
  recorded at night with nobody at the desk, several takes of each and the
  best one kept, because no two flights are alike. A single camera vehicle
  holds real time headless, so these recordings need neither stage 0 nor
  stage 1.
- **The product is the split picture** the owner records by hand today: the
  3D world on the left, RViz on the right, one file. The world's half is
  stage 2's camera and RViz's half is stage 3's capture, joined on the
  flight's clock. The world's half is as dark as the Gazebo window of a
  hand-made recording is since item 17: the lamp's cone and what it lights.
- **Every way of recording is allowed** (the owner, 2026-10-03), the plain
  one included: the windows open on the workstation's own display and the
  screen captured. The recordings are made at night, the workstation is not
  used then, and an open window is in nobody's way. So the stages below are
  the candidates and not the prescription: the Gazebo window with its own
  following camera beside RViz, on the real display, is what the owner
  records by hand and is the first thing to try, and a camera sensor in the
  world or a virtual display is built only where the plain way fails. The
  way is chosen by measurement: the picture, the real-time factor of the
  recorded flight against specification A7, and whether a batch runs a
  night through with nobody at the desk. What the choice must state: the
  workstation's session is Wayland, where a capture of the screen goes
  through the desktop's screencast and not through X; windows have to be
  placed without a person; and a flight with the GUI open is the GUI
  scenario, not the headless acceptance flight.
- **Nothing but the picture is in the picture** (the owner, 2026-10-03). A
  window opened as it is carries what a recording does not want: RViz's
  displays list, its views and tool panels and its toolbars, Gazebo's entity
  tree, component inspector and world controls, title bars, the desktop.
  They cover the flight. A recording shows the two views and nothing else:
  RViz is started with a configuration for recording whose docks, panels and
  toolbars are hidden, Gazebo with a GUI configuration that holds the 3D
  scene alone, and whatever frame remains is cropped out of the capture.
  The recording configurations are files of the repository, beside the
  debugging ones, which stay as they are.
- **The order.** Stages 3 and 2 together, for the recordings; stages 0 and 1
  when item 15 needs four vehicles or the heaviest configuration is to be
  measured. The stage numbers are kept, because other pages name them.

#### Built On 2026-10-04: The Unattended Recording

Stages 3 and 2, for the recordings of item 17's scenarios, by the plain way
the revision above allows, chosen by measurement:

- **A recorded flight is the headless flight with its pictures on the
  desktop** (`RECORD_VIDEO=1`): the server renders headless and the mission
  check runs as in the acceptance, and beside them the Gazebo window opens
  with the 3D scene alone (`gazebo_gui_recording.config`, its following
  camera as in a GUI flight) and RViz in both views, written from the
  debugging configurations with the panels gone and the top-down view
  following the vehicle (`scripts/rviz_recording_view.py`).
- **Each window's picture is taken where it is drawn**
  (`scripts/frame_pace_shim.c`, preloaded into the three windows): on every
  buffer swap the middle of the 3D view, in the shape of a half of the split
  picture, is read back through a pixel buffer object and handed to a FIFO.
  What is read is the view, not the window, so no panel, toolbar or desktop
  can be in the frame, and nothing depends on how the windows lie on the
  screen. The same shim paces the Gazebo window to 24 frames a second: it
  redraws the scene at the display's 144 Hz otherwise.
- **The recorder** (`scripts/record_flight_video.py`, on the host) stores
  the three streams through the GPU's encoder while the flight flies and
  joins them after it: two files a flight, the world on the left and RViz
  on the right, 1920 x 1080, 24 frames a second, cut to the mission from its
  readiness to its result, and checked (size, length against the flight, a
  picture that is neither black nor still).
- **One command a flight, one a night**: `tools/record_flight.sh` and
  `tools/record_batch.sh`, which flies every scenario of item 17 on the
  stereo set round robin
  and writes an index beside the videos. The desktop is kept from going idle
  by an inhibitor while a flight lasts; none of its settings is changed.

Tried and left: the windows read through the X server (it works on the
Wayland desktop, the windows being XWayland's, but each window read cost the
simulator a seventh of its speed), and the desktop's own screen recorder
(not to be driven without a person).

**What the recording costs, and what that decides.** The windows beside a
flight hold the simulator at 0.72 to 0.80 of real time on the stereo set
(r1015 to r1017), under the floor of the host's verdict, and they do so
whatever captures them: stopped in flight the Gazebo window gives back 0.08
and the two RViz 0.13. A recorded flight is therefore a demonstration and
never an acceptance flight (specification A11); each scenario's acceptance is
its headless flight on the same commit. Making a recorded flight count is
this item's remainder: the pictures rendered after the flight from a
recording of its topics, or stages 0 and 1 below, with which the simulation
is slowed on purpose and the windows' price stops mattering. The world's
half is as dark as the location is; on the lidar, which carries no light, it
is black, and flights on the lidar are no longer recorded (the owner's rule
of 2026-10-04, specification A11).

**Recorded on 2026-10-04.** Three passes over the seven scenarios of item 17,
round robin, with nobody at the desk: 27 flights, 54 split files, the index
beside them (`log/videos/2026-10-04/`, kept from the pruning; the six lidar
recordings were deleted since, the batch flies the stereo set alone). Every
scenario has three takes whose flight passed its check but the long flight
under failures, which passed once in five. What the batch showed besides the
pictures:

- **The lidar's estimator was starved by the windows** and two recorded
  lidar flights crashed (r1053, r1066) although the simulator held real
  time: registrations ran over the scan period, the pose reached the
  autopilot up to 1.3 s old, the autopilot stopped fusing it and lost its
  position. Repaired (specification K23): a scan that waited a period and a
  half is let go, never two in a row. Under the same load the recorded
  flight then passed (r1067, 37 scans of 1550 let go), and the headless
  series on the repair is five of five (r1068 to r1072, 2.52 to 3.14 m/s).
- **The long flight under failures does not survive the recording**: an
  eight-minute hold beside phantom occupancy that no longer fades (r1032,
  the register's entry on the memory's decay), an acknowledgement 2.03 m
  from its goal (r1037), two crashes with the estimate stepping under the
  stream's failures and the slowed simulator (r1040, r1054). Headless it
  passes six of six.
- **One descent past the edge of the staging base clipped it** (r1044, the
  simulator at 0.62 of real time); six headless flights of the same scenario
  pass the same edge clean.

#### Stage 0: The Onboard Loop Keeps Simulation Time

The planning tick and the offboard tick move from wall-clock timers to the
node clock under `use_sim_time`, which every onboard node already declares
for its stamps. At a factor of 1.0 nothing should change but timer jitter,
which is what the acceptance measures: both series on the one commit,
against both series flown on the commit before it (not against an older
base: the stack has moved through items 19 and 17 since this was written),
the tick and planner percentiles beside their debt figures. At a
factor below 1.0 the loop then slows with the world and the load falls with
the factor; what remains unequal is the wall-clock latency of the transport
and the planner's 150 ms budget, which become shorter in simulated seconds by
the factor, so a slowed flight still flatters the stack by that much and its
speed figures are never compared with a real-time series. The stage lands
first because without it a slowed run neither lightens the host nor tells
the truth. The register's tick past its 20 ms deadline (P2) is re-measured
here, on the node clock, and the deadline question is decided on those
percentiles; the rework of the tick, if one is wanted, is not this item's.

What the stage has to state before it changes anything: the audit. Twelve
wall-clock timers sit in nine sources (the planning tick, the offboard tick,
three in the mission monitor, two in the controller's interfaces, the truth
adapter, and the cooperative agent, referee, spectator and diagnostics mux),
and 62 sources read the monotonic clock for budgets, latencies and
watchdogs. The audit lists each and says which follows the simulation: a
period or a freshness watchdog does, a compute budget (the planner's 150 ms,
the assembly's 12 ms) does not, since it measures the host. Startup waits
for `/clock`. `mppi_offboard_node.cpp` stood at its 1000-line cap then, so its
change came with a cut elsewhere in it; on 2026-10-09 the node was split into
a header and three sources (the session and the tick, the horizons and the
setpoints, the autopilot's state), the owner's decision.

#### Stage 1: The Factor As A Parameter Of The Run

`<real_time_factor>` becomes an input of the environment materialization,
which already rewrites the worlds it installs, and an environment variable
of the simulation scripts with 1.0 as the default; the runtime manifest
records the factor asked for and the resource record keeps reporting the
one achieved. The quiet-host gate is unaffected: it reads processes, not the
factor. A cooperative flight of four lidar vehicles at 0.5 would then cost
the host what two cost at 1.0, which the workstation holds (item 15), at
twice the wall time: twelve minutes for a six-minute flight; that flight is
item 15's. Here the factor is proven on one vehicle. The register's
heaviest configuration (S3), the stereo pair beside the lidar at a factor of
0.83 with the loop on the wall clock, is flown here at 0.5 with the loop
slowed with the world, which is the first time its figures mean anything;
they are compared with each other, never with a real-time series.

#### Stage 2: The Picture Written Without A Screen

A spectator camera as a sensor of the world, on the vehicle the spectator
selection names (the cooperative missions already select and reselect a
spectator) or at a stated pose, bridged like the pair's frames and written
to a video file by a recorder that consumes the image topic, in the run's
directory beside the logs. Resolution, rate and the camera's placement are
stated with the cost of the extra render on the GPU, which the camera
profile already loads to 40 percent at real time and which the factor of
stage 1 relieves. The recording plays at the flight's true speed and is a
product of every headless run that asks for it, with nobody at the desk.

In the dark location this picture shows the cone of the vehicle's lamp and
nothing else, which is true to the flight and says little about it alone.
It is the left half of the split recording, beside stage 3's RViz, and is
built with it. Whether the
camera's own gain may brighten it is stated with the recording: a gain is
the camera's, a light would be the location's and is not allowed.

#### Stage 3: RViz In The Background

Built first, and the recording this item delivers (revised on 2026-10-03):
in a dark location RViz is where a flight can be seen.

The only way to record RViz without a person is a virtual display: `Xvfb`
with software rendering, or a second X server on the GPU with a dummy
screen, and `ffmpeg` capturing it. The container image carries neither
`Xvfb` nor `ffmpeg` today; both are added to it. The capture runs on the
wall clock: at a factor of 1.0, which a single camera vehicle holds
headless, it is the flight's own speed to within the factor the resource
record samples, and at a factor below 1.0 it is slow motion by a varying
amount and is re-timed afterwards from that record.

What the stage delivers, for every scenario that asks for it by one switch
of the run: RViz started on the virtual display with the repository's
configuration and a camera that follows the vehicle, the capture written to
the run's directory beside the logs from the mission's start to its result,
and the simulation run headless as the acceptance flights are, so that the
recorded flight is an ordinary one. The cost of RViz's rendering beside the
flight is measured: a recording that pushes the real-time factor under 0.95
is not a recording of the flight the acceptance flies, and software
rendering is replaced by the GPU server if it does. The world camera's
recording of stage 2 and this capture are joined side by side into one
file, the world on the left and RViz on the right, aligned on the mission's
start.

Nobody moves the view during a recording: it is what the configuration
says, following the vehicle, for the whole flight. One fixed view loses the
vehicle behind a floor or in a shaft where a person at the desk would have
turned it, so **every recorded flight is captured in both of the
repository's views by default**, the third-person one
(`city_nav_debug.rviz`) and the top-down one
(`city_nav_debug_top_down.rviz`), two RViz instances on the one flight. Each
gives a split file of its own with the same world half, and the better one
is chosen when the recording is cut. One view alone is a switch of the run.
The second instance's cost is in the measurement above: both together must
leave the real-time factor at 0.95 or over. The memory's cloud in RViz is
drawn translucent as it is and does not hide the vehicle; nothing is
changed there. A batch launcher flies a list of scenarios one after another,
several takes each, unattended.

#### Measurement And Completion

Stages 3 and 2 are complete together when an unattended batch has recorded
every scenario of item 17 with nobody at the desk, each recording two split
files, the 3D world on the left and RViz on the right, one with the
third-person view and one with the top-down view, playable from the
mission's start to its result, with no panel, list, toolbar or desktop in
the frame, the real-time factor of each recorded flight at 0.95
or above, and the cost of the capture stated; at a factor below 1.0 a
capture re-timed to the flight's clock within one second over the flight.
Stage 2 is complete when a headless run writes a playable recording of its
whole flight from a camera in the world without a display server, with the
GPU cost stated. Stage 0 is complete with both acceptance series green on
its commit, against both series on the commit before it, and the tick and
planner percentiles reported beside the previous ones. Stage 1 is complete
when a single-vehicle flight at a factor of 0.5 reaches its goal with the
factor asked for in the manifest and the one achieved in the resource
record, and the heaviest configuration (S3) has been flown at 0.5; the
four-vehicle cooperative flight at 0.5 is item 15's.

**Repaired after** (the technical-debt goal, 2026-10-12): the long flight under failures stood near B below real time (P10). r1110 stood in a component its planner believed closed, the retreat along its trail refused; r1365 (fba5bead) stood with its way home open on the map while the feasibility search found, swept and rejected the same edges beside a wall on every update, because every change of the world cleared the edges it had rejected. Repaired (3223df80): a rejected edge stays withheld until the world changes within one lattice step of it; the planner reports the trail retreat's attempt and the withheld edges. B and back on the goal's final commit (bc7c16a9): three of three at 0.6 (r1369 to r1371) and two of two at 1.0 (r1372, r1373), home, landed and disarmed at the start. What a recorded flight cost is repaired as well (the goal's part 6, A11): a flight is rendered after it, flown at real time with no window (`tools/render_flight.sh`; r1409: 0.88 of real time at the median, the recording ok).
### 23. Flight Through Moderate Smoke (Completed)

Shipped in [v0.6.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.6.0) on 2026-10-24; closed on 2026-10-17 (d56f0f85 on 7bc3941b); five of five to
B in truth through a room of moderate smoke on the lidar (r1675 to r1679) and
on the stereo set (r1705 to r1709), the speed under smoke the requirement K43. What was asked for and how it was built is kept below as it was
written; this is what came of it.

**Type:** dependent realism stage. Decided by the project owner on
2026-10-03.

**Hard prerequisites:** item 18, whose stage 1 puts smoke into the simulator
and whose stages 2 and 3 detect it; item 17 stage 0, the contract that reads
the frame.

**Validation environment:** Urban Circuit Practice 01, the point-to-point
mission, on the stereo set and on the 3D lidar.

Item 18 handles smoke the vehicle cannot see through: a local plume is a
measured prohibition and the vehicle flies around it or home. This item is
the other half: smoke the vehicle can see through, not in one place but
filling whole rooms, which it has to fly **through**. It needs no new rule.
The braking contract already ties the speed to the range the frame measures
(specification K9): a range above the margin is a slower flight, a range
below it is item 18's prohibition, and where one ends and the other begins is
a measurement, not a setting.

What the flights look like once the item lands:

- **Rooms, not the location.** Several rooms are filled with moderate smoke
  wall to wall; the rest of the location is clear. A location filled
  throughout would only move every figure at once.
- **One smoky room is always on the way**: in every ordinary flight the
  route to B passes through a room of moderate smoke, as every ordinary
  flight carries item 18's plumes off the way. Both sensor sets fly it.
- **The smoke is drawn in RViz**, as every evaluation object is.

Three hard places, each measured before anything is built:

- **The vehicle's own light.** The light sits beside the cameras, and smoke
  scatters it back into them: a veil that lowers the contrast the matcher
  and the feature tracker live on, worst exactly where the light is
  strongest. What the confident range and the estimator's tracked features
  become in smoke lit from the camera's own position is the first
  measurement; a light set apart from the pair, or polarized, is the remedy
  to compare.
- **The lidar's false returns.** Particles return the beam. The memory must
  not write them as walls, or moderate smoke becomes item 18's prohibition
  by accident; it must not ignore a wall behind them either. Last-return
  selection, intensity and the returns' persistence between scans are what
  there is to tell them apart with.
- **The simulator.** Everything above depends on how Gazebo shows smoke to
  a camera and to a lidar, which item 18 stage 1 settles; if its smoke is a
  visual effect only, this item starts with the sensor models. Settled
  (2026-10-14): smoke is a model the sensors read (specification A13), with
  the lidar's single strongest echo; last-return selection needs the model
  to report more than one echo a ray first.

**Size:** L to XL.

### Measurement And Completion

Measure, per density of smoke and per sensor set: the contract's measured
range, the speed it admits, the estimator's tracked features and drift, the
false occupancy the memory holds inside the room and the walls it misses.

This item is complete when, with one smoky room on the way in every flight,
five flights on the stereo set and five on the 3D lidar reach B in truth
with no contact, the mean flight speed is recorded as the requirement under
smoke, and the memory of the smoky room holds no occupancy the truth does
not.

**Measured and flown on 2026-10-16 and 17** (`sim-urban-smoke-rooms-headless`:
the west hall at (-20,22.5) filled wall to wall with 0.1/m, on the way, and
the tunnel's mouth at (18,-6) beside it; the series in `log/tools/part7/`).
The three hard places, measured before the flights:

- **The vehicle's own light.** The pair through 0.1/m matches a wall 4 m
  off whole and one 8 m off not at all (`tools/smoke_rig.py`,
  log/tools/part7/rig_last); the light set apart lowered the veil and
  gained nothing (item 18 stage 1). The estimator replayed over 11 m of
  flight through 20 m of 0.1/m: 0.88 m off at the end (1.67 at most)
  against 0.41 (0.62) clear; through 0.2/m 0.33 (2.93); the features held
  (84 to 92).
- **The lidar's false returns.** The relay's strongest echo returned the
  smoke a metre off and hid the walls inside 0.3/m; the lidar reports its
  last echo over the threshold (A13, a driver set to last return) and reads
  a wall 8 m on through 0.1 and 0.2/m in every forward ray, 15 m on through
  0.1/m in 93 percent; dense smoke, 3/m, still returns the smoke. In the
  memory the smoke's own return is a miss to its range and nothing more
  under 0.01 of a matte surface's intensity, about 0.5/m (K37): read as
  dense, the room closed in front of the lidar at 7 m and the vehicle
  turned back (r1661). The relay reads a ray in steps that follow the
  zone's density, or a room of 26 by 40 m starved it to 7 scans a second
  (r1659).
- **The simulator**: settled by item 18 stage 1 (A13).

The flights, each at a real-time factor the host sustained (0.8 on the
stereo set, K25):

- **The lidar reached B in five of five**: r1675 to r1679, 0.11 to 0.52 m
  in truth, no contact, 2.16, 2.28, 2.33, 2.53 and 2.45 m/s (the clear
  flights 1.81 to 2.59). The memory of the smoky hall holds 0.2 to 0.9
  percent of its occupied voxels with no truth occupancy within 0.5 m,
  against 0.2 percent in the clear flight r1667.
- **The stereo set, first series (0455d22e): three of five in truth**:
  r1669 0.74 m, r1672 1.36 m, r1674 1.19 m; r1670 and r1673 came 2.85 and
  3.50 m off. No contact. 1.11, 1.32, 1.35, 1.33 and 1.34 m/s. The miss had
  a root cause of its own, found on 2026-10-17 by a recorded flight replayed
  offline (0.6 m of drift offline against 2.25 m in flight) and the heading
  sigma logged: the filter's first step after the declared pose spans the
  frame's latency and was read as a hole in the IMU stream, which gave the
  heading, which no feature observes, 9.5 degrees of uncertainty for the
  whole flight, and every update walked it (specification K28, repaired in
  5d6443bd; two of seventeen clear flights since 2026-10-14 had missed the
  radius by it too).
- **The stereo set, second series (e9d26309, the estimator repaired): four
  of five in truth**: r1683 1.23 m, r1684 0.93 m, r1685 1.14 m, r1687
  1.37 m; r1686 came 2.65 m off (2.25 m horizontal, 0.72 m vertical), the
  first-pass drift the register's L1 names: the estimate under-reads the
  distance flown by 0.3 to 0.6 percent in every flight and rises 0.10 to
  0.24 percent of the path above the truth, and r1686 added a random walk of
  1.5 m across the east hall. No contact. 1.38, 1.28, 1.26, 1.29 and
  1.21 m/s. The memory of the hall: 0.9 to 1.7 percent phantoms (the clear
  flight r1666 0.4). The frame stamp offset swept on two records (0 to 6 ms)
  moves the scale through 1.000 near 2 ms and the error at B within its
  noise, so the offset stays at the calibrated 4 ms.

- **The stereo set, third series (7bc3941b, the principal point at the
  pixel centres): five of five in truth**: r1705 1.38 m, r1706 0.44 m,
  r1707 1.16 m, r1708 1.01 m, r1709 1.07 m; 1.28, 1.37, 1.24, 1.28 and
  1.28 m/s; no contact; the memory of the hall 0.5 to 1.0 percent
  phantoms. The second series' systematic rise of the estimate (0.10 to
  0.24 percent of the path, every flight) had a root cause of its own: the
  pair's principal point stated at the frame's centre (640, 480) where the
  pixel coordinates the tracker and the depth use put it half a pixel in,
  at (639.5, 479.5): 0.08 degrees of pitch and yaw (specification K33,
  repaired in 67e2489e and 73cf6867; the records of r1680 and r1682
  replayed at the pixel centres end 0.07 m off vertically instead of 0.43
  and 0.55). In flight the rise is gone (r1705: 0.08 m over 422 m).

**The speed under moderate smoke is recorded as the requirement**
(specification K43): the lidar 2.1 m/s, the stereo set 1.1. From 2026-10-17
to 2026-10-24 the moderate rooms were part of the ordinary flight (F4: the
location's smoke its default), so every acceptance flight crossed the west
hall; since 2026-10-24 the ordinary flight is clear and no smoke flight is
flown (the owner's rule). **The item is
complete on both sets**: five of five to B in truth on the lidar
(r1675 to r1679) and on the stereo set (r1705 to r1709), no contact, the
way through the room, the contract's speed in it and the memory of it
measured. What the estimator still carries is the first-pass drift the
register's L1 names, without its two systematic parts: the scale under-read
of 0.3 to 0.6 percent stays, the rise does not.

### 24. Item 19's Proof, Flown (Completed)

Shipped in [v0.6.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.6.0) on 2026-10-24; closed on 2026-10-16 (06d44c27 on 76367bee); item 19's proof
flown on the lidar five of five in the blocked corridor (r1616 to r1620, the
flood through voxels the body fits in, K16, the grazing ray K42), the stereo
set home by the ladder since the pair cannot map a plume from outside (F15). What was asked for and how it was built is kept below as it was
written; this is what came of it.

**Type:** validation debt of item 19. Decided by the project owner on
2026-10-03, restated the same day.

**Hard prerequisites:** none of its own. It is closed by a flight series
another item flies anyway (below).

Item 19's topological proof that a goal is unreachable has never fired in a
flight: it is held by twelve unit tests alone (specification F15). Every
return flown was the light's battery or the light's judgment. What this item
validates is the algorithm, the proof that point B is **physically**
unreachable, and nothing else about the flight:

- **The sensor set does not matter**, and neither does what closes the way.
  The proof reads the memory, not a sensor: the 3D lidar serves, the stereo
  set serves, smoke serves, a physical partition serves.
- **The return is by the proof, not by the battery.** In these flights the
  vehicle is not bounded by its light's charge: the goal is given up with
  `trigger=topological`, and a flight that returns by `battery` or by
  `unreliable_light` does not count. On the stereo set the charge is set so
  that it cannot be what turns the vehicle home, or the lidar is flown,
  which carries no light battery at all.
- **The memory's decay stays off** (specification K10), so that what the
  vehicle has seen stays seen.
- **The reachable part of the location is small enough** to be explored in
  minutes, not an hour.

**What closes this item.** Item 18's blocking scenario, "smoke closes the
passage to B, no route exists, the vehicle flies home", flown and inspected
with the goal given up by the proof. When that series passes, this item is
complete: no flight of its own is needed, and nothing is re-flown with
another barrier.

What has to hold in those flights, and is checked in them:

- **The closure is marked densely enough to close.** Evidence laid rays
  apart let the goal's region leak round it when B lay in the dark (r816).
- **No other trigger speaks first.** A vehicle blind for 3.5 s judges its
  light unreliable and turns home (K12) before any proof stands; the
  scenario lets the proof speak, by the order of the triggers or by flying
  the lidar.
- **What else leaks.** Walls never looked at close by themselves, because
  the planner flies to every opening it believes in; free voxels behind
  true walls do not, and are measured on a memory snapshot of the flight.

Complete when five flights of item 18's blocking scenario give the goal up
with `trigger=topological`, the truth grid confirms no way existed, and the
vehicle is home in truth, on either sensor set.

**Completed on 2026-10-16.** On the lidar the blocking scenario gave the goal
up by the proof in ten of ten valid flights (r1576 to r1580 on e471157b,
r1616 to r1620 on 76367bee; r1556 and r7 to r10 before them), within about
110 s of the plume's face, and the vehicle came home 0.15 to 0.51 m from the
start in truth without a contact; the truth grid confirms no way existed
(`log/tools/truth25/flood`, the plume as a sphere of 3.5 m: the start's side
6 730 m3, B outside it). What it took, each measured on a flight and
recorded in the specification: the lidar's smoke echo over its pulse's range
gate (A13; the plume had been invisible from 4 m, r1546 and r1547 crashed in
it), a scan of smoke alone read as an aerosol (K37), the proof's floods
through the voxels the body's radius fits in (K16; the plume's face marked a
beam apart was a sieve, r1549), and a grazing ray carving nothing of a
surface (K42; the start's side opened under the hover within a sample, r1564,
r1566). On the stereo set the same scenario is given up by the ladder in
smoke (K40, `trigger=smoke`), not by the proof: the pair cannot map a plume
it cannot see into, so no closure stands in its memory. The ladder was
withdrawn on 2026-10-18 (the owner), the scenario admits the proof's trigger
alone, and on the stereo set it is open.

### 25. The Estimator On Real Recordings (Completed)

Shipped in [v0.7.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.7.0) on 2026-10-31; closed on 2026-10-27 (dba0daff, the root goal's part 5;
specification K50): the visual-inertial estimator replayed on EuRoC V1 beside OpenVINS (ours its equal or better but
on the hard sequence), the lidar-inertial one on NTU VIRAL's eee_01 beside FAST-LIO (0.20 against 0.42 percent, the
sweep stamped at its middle), the tool image `docker/Dockerfile.tools` apart from the flight; TUM-VI stays not done. What was asked for and how it was built is kept below as it was
written; this is what came of it.


**Type:** validation without a vehicle. Discussed with the project owner on
2026-10-09 and recorded; begun on 2026-10-10 by the owner's word, the first
step done on 2026-10-11 (below).

**Hard prerequisites:** none. It needs no hardware and no simulator.

The offline replay of the visual-inertial estimator (`tools/vio/replay_vio.cpp`,
`tools/vio/dark_drift.py`) runs the filter over a flight's record (frames, IMU,
truth) with no simulator. The records come from Gazebo today; the same replay
can take a public recording from a real vehicle, and that is the only way,
without a vehicle, to learn how the estimator behaves on real sensor noise
and whether anything in it is fitted to Gazebo. It also carries the debt of
the reference visual-inertial system ([technical_debt.md](technical_debt.md),
Localization): the reference and ours can be compared on the same record.

Candidate recordings, all public, each with a calibration and a reference
trajectory in the role Gazebo's truth plays here:

- EuRoC MAV (ETH): stereo and IMU on a drone, a machine hall and a room,
  reference from a laser tracker and motion capture. The first check and the
  industry's common one. 752 x 480 global-shutter stereo with radial and
  tangential distortion.
- TUM-VI, UZH-FPV: wide-angle stereo and IMU, corridors; aggressive flights.
  Drift over a first pass, the tracker's limits.
- Hilti SLAM Challenge, NTU VIRAL: 3D lidar and IMU, for the lidar-inertial
  estimator.
- SubT-MRS: underground, darkness, smoke, dust, with lidar, cameras and a
  thermal camera: the material of items 17, 18, 22 and 23.

What it takes, in order:

1. A converter from the recording's layout (images, IMU CSV, reference CSV)
   to the replay's record. Small for EuRoC.
2. The camera model as configuration, not geometry derived from the field of
   view: `stereo_depth_node` and the estimator take the intrinsics from
   `horizontal_fov_rad` and the image size (1280 x 960) and treat the pair as
   ideal and rectified, which Gazebo's cameras are and real ones are not.
   Intrinsics, distortion, the baseline, the camera-to-IMU extrinsics, the
   IMU's noise and the time offset come from the recording's calibration,
   and the frames are rectified first.
3. The comparison with the reference the way `dark_drift.py` compares with
   the truth.

The same path serves the stereo depth and the obstacle memory, fed with the
recording's frames, and the lidar-inertial estimator with the recording's
clouds.

What it cannot show: the loop is open. The vehicle in the recording flew as
it flew and does not answer to the stack, so the planner, the control and the
braking contract stay in the simulator. A first step that fits in a day: one
EuRoC sequence through the replay; the drift against the reference beside the
0.1 to 0.4 percent of the path the simulator shows.

### The first step, done (2026-10-11, specification K33)

The three steps above for EuRoC: the pair is configured by its calibration
and rectified in both camera nodes (the simulated pair passes untouched),
`tools/vio/euroc_to_replay.py` converts a sequence, `tools/vio/euroc_report.py`
measures a replay against the reference. Vicon room 1 from the ETH Research
Collection (DOI 10.3929/ethz-b-000690084), the data outside the tree:

| Sequence | Path | ATE (4-DOF aligned) | RTE over 10 m | At the end |
| --- | --- | --- | --- | --- |
| V1_01_easy | 58.6 m | 0.050 m | 0.183 m | 0.11 % of the path |
| V1_02_medium | 75.9 m | 0.046 m | 0.111 m | 0.17 % |
| V1_03_difficult | 78.9 m | 0.115 m | 0.165 m | 0.42 % |

Beside the simulator's first passes (0.1 to 0.4 % of the path) the real
recordings drift alike; the details are in
[localization.md](localization.md). Not done yet: the machine hall
sequences, TUM-VI (its fisheye pair needs another camera model; the archive
of room 1 is downloaded), the stereo depth and the memory on the
recordings, the lidar recordings, a reference system on the same records.

**Done on 2026-10-27 (the root goal's part 5; specification K50;
`docs/localization.md`):** the two steps below. OpenVINS beside ours on
V1_01, V1_02 and V1_03 (the machine hall's server answered nothing): ATE
0.057 / 0.080 / 0.058 m against ours 0.050 / 0.046 / 0.115, the relative
error over 10 m 0.082 / 0.092 / 0.083 against 0.065 / 0.047 / 0.130, the end
0.31 / 0.23 / 0.08 % against 0.11 / 0.17 / 0.42 %: ours the reference's equal
or better but on the difficult sequence. NTU VIRAL's eee_01 (an OS1-16 sweep
that moves) through ours and through FAST-LIO: stamped at the sweep's start
ours loses its map at 228 s; stamped at the sweep's middle (the one probe)
it drifts 0.20 % of 237 m (ATE 0.255 m, the registration p95 32 ms);
FAST-LIO with per-point compensation 0.42 % (ATE 0.379 m). The board's
driver needs the stamp at the sweep's middle at least; the tool image is
`docker/Dockerfile.tools` (`tools/tools_image.sh`), nothing of it in the
flight. TUM-VI stays not done.

### What came next (recommended on 2026-10-13, done on 2026-10-27)

The owner's question whether ready estimators would have served better
([design_questions.md](design_questions.md): not in vain, not to be redone,
to be added to) ends in two steps here, both on recordings and both before
any hardware:

1. A reference estimator, OpenVINS, over the same EuRoC sequences beside
   ours: the cheapest measure of how good ours is. It needs Ceres and
   Boost.Filesystem in a tool image apart from the flight image. The owner
   set it aside on 2026-09-25 until the drift rework
   ([technical_debt.md](technical_debt.md)); this recommends it before the
   hardware instead, and the decision stays the owner's.
2. One public lidar recording (Hilti or NTU VIRAL) through the
   lidar-inertial estimator and through FAST-LIO2: a real sweep moves during
   its 100 ms and ours does not compensate it, and the replay decides
   between writing the compensation and adopting FAST-LIO2 for the lidar
   build ([hardware_builds.md](hardware_builds.md)).

### 28. The MPPI Engine Beyond CUDA (Completed)

Closed on 2026-11-02 by record, waiting for the board: steps 1 and 2 (the rollout
counts flown, way A the CPU engine and way B the Vulkan engine, both held to the
CUDA engine by parity) shipped in [v0.7.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.7.0)
on 2026-10-31; step 3, the measurement on a board without NVIDIA, is item 37's
point 1 (the owner's decision of 2026-11-02, so that the roadmap above Completed
holds only what can be worked on). What was asked for and how it was weighed is
kept below as it was written.

**Type:** new capability, deferred; weighed on 2026-10-13 at the project
owner's question (can the stack do without CUDA, or carry two backends), no
decision taken.

**Hard prerequisites:** none for step 1 (flights in the simulator); a chosen
onboard computer without an NVIDIA GPU for step 3.

**Where CUDA is.** In the MPPI engine alone: six files in `src/mppi/`
(`*.cu`, `*.cuh`, about 3 400 lines) and about twelve kernels: the sampling
noise, the rollouts against the ESDF, the reductions of costs and weights,
the control update. Nothing else of the stack uses CUDA. The boundary is one
class, `MppiCudaEngine` (`updateEsdf`, `plan`), with one consumer,
`MppiController3D`, so another implementation can stand in its place without
touching the rest. Today the planner is not built at all without CUDA
(`production_mppi_node` sits under `DRONE_CITY_NAV_ENABLE_CUDA_MPPI`), so the
stack does not fly without it. Two things make a port easy: the ESDF is read
through a texture with point sampling, not the hardware's interpolation, so
a lookup off the GPU gives the same value; the noise is a counter hash, not
cuRAND. Two make it harder: the kernels' functions are `__device__` only (a
host-and-device macro exists for two helpers), and the CPU reference
(`simulateReference`), with which the engine re-simulates the sequence it
selected, is a second implementation of the same model, not the kernel's code.

**What a CPU costs, measured.** One rollout of the CPU reference, 120 steps
(the 6 s static horizon), the urban body (0.82 m envelope, 12 x 2 x 3
samples, the broad phase on), a 0.25 m ESDF of 40 x 40 x 16 m
(`drone_city_nav/tools/mppi_cpu_rollout_benchmark.cpp`, built with the
package, on the development host's Zen 3 with the host quiet; a first
measurement under another task's load read 101 and 1151 us):

| | Open space | A corridor (walls 1.5 m either side, the floor 1.5 m below) |
|---|---|---|
| One rollout on one core | 61 us | 850 us |
| Rollouts eight threads finish in 8 ms | about 1000 | about 73 |
| On the GPU today (RTX 3060 Laptop) | 8192 in 6.4 ms | 8192 in 6.4 ms |

A gap of 8 to 110 times, the corridor's the one that counts: the routes run
within 2 m of a wall half the time (roadmap item 30). The reference is not
written for speed and a port of the kernel with SIMD would be several times
faster, but an Arm core (Cortex-A78) does about half of a Zen 3 core, and
the rest of the stack already takes 3.4 to 5.7 cores at p95
([resource_budget.md](resource_budget.md)): a CPU in flight would carry tens
to a few hundred rollouts, another controller, tuned again from the start.

**What a Jetson costs too.** The Orin NX 16GB's GPU does 1.9 to 2.4 TFLOPS
in FP32 (1024 CUDA cores at 918 to 1173 MHz), the RTX 3060 Laptop about 11:
the 6.4 ms of rollouts become 30 to 40 ms against the 20 ms tick, and the
rollouts (`rollouts`, 8192) fall to about 1500 to 2000 on the Jetson the
stack is sized for ([hardware_builds.md](hardware_builds.md)). How the
controller flies with fewer rollouts is therefore needed whatever the
vendor, and it is the same number that says whether a weaker GPU of another
vendor is enough.

The ways, weighed:

| Way | Runs on | Size | For flight |
|---|---|---|---|
| A. A CPU backend: the kernels' bodies as shared host-and-device functions, the rollouts in a loop over threads | anything | M: one to two weeks, with the parity tests against the GPU | No (the table above). For continuous integration, development on a machine without NVIDIA and offline replays; the rollout model becomes one code instead of two |
| B. A second backend in Vulkan compute or OpenCL | Vulkan: NVIDIA (the Jetson too), Qualcomm Adreno, Arm Mali, Intel and AMD integrated GPUs; OpenCL: the same but the Jetson, which ships no OpenCL | L to XL: about 1 300 lines of kernels again, the host side, parity tests, a board with such a GPU to test on | Yes, where the GPU is strong enough |
| C. Vulkan in CUDA's place | every GPU, one code | XL: on the Jetson likely slower and harder to debug; the controller's core, long tuned, at risk | Yes |
| D. SYCL or Kokkos, one C++ source | NVIDIA, AMD, Intel, CPUs | L | The mobile GPUs (Adreno, Mali) are poorly served, so the main case, the VOXL 2, stays closed |

What a backend without CUDA would give: a free choice of vendor (the
ModalAI VOXL 2 above all: the autopilot on board, 16 g, $1 250 with it,
against an Orin NX at $999 since July 2026 plus a carrier board and a
Pixhawk), independence from NVIDIA's prices, and continuous integration
without NVIDIA (way A). Counted build by build it saves 5 to 20 percent of
a vehicle, simplifies the hardware only on the VOXL 2 and the software
nowhere ([hardware_builds.md](hardware_builds.md), "Cheaper Or Simpler
Without CUDA?"); the vehicle is meant to be made in numbers
(specification R6), so a saving per vehicle counts against a fleet and the
backend is a candidate, not a curiosity; the larger lever is the stack's own
appetite for compute, which step 1 starts to measure. What it would not:
the rest of the stack needs 3.4
to 5.7 Zen 3 cores at p95 whatever runs MPPI, so on boards with four large
Arm cores (Raspberry Pi 5, RK3588, the VOXL 2) the CPU becomes the limit
once MPPI has moved to their GPU. The boards that would fit are in
[hardware_builds.md](hardware_builds.md).

The order:

1. Fly the controller at 8192, 4096, 2048 and 1024 rollouts in the
   simulator (the parameter exists; camera and lidar series): the number the
   Jetson needs anyway (item 27) and the one that decides whether a GPU of
   the Iris Xe or Adreno class is enough. With it, the onboard budget
   emulated on this host before any board (the discussion of 2026-10-19):
   the onboard processes confined to a core set of the Orin's class (four
   to six logical cores, `taskset` or a cgroup), the simulator and the
   autopilot on the rest; the launcher's subsystem masks of today
   (`ENABLE_SUBSYSTEM_CPU_AFFINITY`, control 0 to 7, planning 4 to 15,
   diagnostics 12 to 15 of 16) overlap and exclude nothing. The same
   confinement is what would let a flight share the host with the owner's
   other work (A4, A7): on the 8 physical cores the camera flight takes
   7.6 cores of load at the median (r2070) and keeps a real-time factor of
   0.85 to 1.00, 3 to 18 percent above A7's floor, so a browser's two or
   three threads void it today (r2074, r2075, r2078 at 0.78 to 0.81).
2. Way A when continuous integration or development without NVIDIA is
   wanted; not a way to flight.
3. Way B only for a chosen board without NVIDIA, the VOXL 2 most likely,
   inside item 27; CUDA stays the backend of the Jetson. **The owner's
   emphasis of 2026-10-24:** the board way B is built for is the VOXL 2, as
   the support of a possible entry into the United States government
   market, where the rules on parts (NDAA section 848, the Blue UAS lists)
   exclude Chinese-made flight controllers, cameras, radios and lidars
   (Holybro's Pixhawk, Arducam's pair, Livox, Unitree, Rockchip) and the
   VOXL 2 covers the computer, the autopilot and the cameras in one listed
   board. The Jetson itself is not excluded (a compute module of a United
   States company); what a Jetson build would have to replace for that
   market is its autopilot and its cameras. The market is still not set
   (specification R6); this is an emphasis, not a decision to build way B
   now, and the lists are to be checked against the buyer's rules when the
   market is chosen. What the board would take in full is item 37.

**Step 1 done on 2026-10-26** (the root goal of 2026-10-24, part 3;
specification K48, `MPPI_ROLLOUTS` sets the count for a flight): eight
groups of five clear flights, r2191 to r2234, no contact in forty.

| Set | Rollouts | Mean speed, m/s (min) | B by the truth, max | Holds, % | Tick p50 / p95, ms | GPU, % |
|---|---|---|---|---|---|---|
| stereo | 8192 | 1.390 (1.333) | 1.16 | 0.90 | 22.7 / 29.6 | 34 |
| stereo | 4096 | 1.380 (1.324) | 1.94 | 0.82 | 22.5 / 29.3 | 33 |
| stereo | 2048 | 1.411 (1.349) | 1.38 | 0.96 | 22.6 / 29.7 | 32 |
| stereo | 1024 | 1.418 (1.326) | 1.13 | 0.89 | 21.6 / 28.5 | 32 |
| lidar | 8192 | 2.375 (2.143) | 0.64 | 2.4 to 2.7 | 25.1 / 33.2 | 39 |
| lidar | 4096 | 2.424 (2.283) | 0.74 | 2.1 to 2.7 | 24.3 / 32.1 | 37 |
| lidar | 2048 | 2.375 (2.188) | 0.49 | 1.8 to 2.8 | 24.2 / 32.3 | 37 |
| lidar | 1024 | 2.192 (1.900) | 0.77 | 2.3 to 2.9 | 23.8 / 31.4 | 35 |

The stereo set's speed and arrival hold at 1024 as at 8192; the lidar's
hold to 2048 and lose 8 percent at 1024, one flight under R3. The true clearance of the modelled body (0.55 m, larger than the airframe) in the middle of the flight, the pad and the landing left out: its least value touches 0.00 in every group, the 8192 ones included (a graze of the modelled body, no contact), so the clause that tells the groups apart is the seconds under 0.10 m, and it is set by one flight in five: the 8192 groups' most 1.3 s (stereo) and 0.8 s (lidar); stereo 4096 3.6 s (r2208), 2048 0.7 s, 1024 5.3 s (r2229); lidar 4096 3.7 s (r2212), 2048 3.1 s (r2220, r2222), 1024 2.5 s (r2231). By the rule read as written the stereo set's count is 2048 (1024 fails the clearance clause by one flight) and the lidar's stays 8192 (every lower count fails it by one or two flights while keeping the speed to 2048); the means of the seconds, 0.2 to 1.1 s on the stereo set and 0.5 to 1.2 s on the lidar at every count, do not separate the counts, and ten flights a group would be needed to. The tick on the development host
barely follows the count: the MPPI's GPU share is the 6.4 ms at 8192
measured above, the rest of the tick is the CPU's; so on this host the count
is no lever, and on an Orin, where the 6.4 ms become 30 to 40, it is the
lever: 2048 rollouts there cost about what 8192 cost here; the counts
by the rule are 2048 for the stereo set and 8192 for the lidar
([hardware_builds.md](hardware_builds.md), specification K48).

Complete, step by step: (1) the series at the four counts with the mean
speed, the holds and the closest true clearance against 8192 (done, above); (2) the engine
built and its unit tests run on a machine without CUDA, the parity tests
holding the CPU backend's costs to the GPU's on the same noise; (3) a flight
series on the board.

**Step 2, way A, done on 2026-10-30** (the goal of 2026-10-29, part 3;
code f60c2928 to fa16e3af; specification K54). The rollout model is one
host-and-device body, `src/mppi/mppi_rollout_body.hpp` (the sampled noise,
the dynamics, the body's ESDF query through a lookup functor, the costs of a
rollout, the sequence limiter); the CUDA kernels are shells around it (the
texture read, the thread indexing and the block reductions stay the device's)
and the CUDA path flies as before (r2483: the tick 22.7 / 32.0 ms against
K53's 23.1 / 31.1). `MppiCpuEngine` runs the same stages on the host in plain
loops behind the engine interface `MppiEngine`; the controller makes the
engine by `mppi_engine` (cuda, the default, or cpu; `MPPI_ENGINE` of a flight).
The host library `drone_city_nav_mppi` and the planner's component build
with `DRONE_CITY_NAV_ENABLE_CUDA_MPPI=OFF` (156 unit tests there, the
controller's lifecycle test on the CPU engine); the parity test holds the
two engines to the measured spread on the same inputs: 3.4e-6 m/s^2 on the
controls, 2.4e-6 relative on the weight sum and the sample fraction, 1.7e-6
on the selected cost (bounds 1e-5). The CPU engine in flight at 256 rollouts
(r2482, cameras): 1.474 m/s, B 1.48 m, no contact; the tick 113.6 / 144.4 ms
(the MPPI update 98.9 / 127.2 ms, 0.39 ms a rollout of 80 steps on one
thread), the planner node 1.90 cores against 1.48 on CUDA: a number, not the
flight's engine. Not in the CPU engine: the cooperative candidates and the
separation acquisition of item 15's missions. The host evaluator
`simulateReference` stays what it was (it reads the footprint through the
known-clearance evidence and tracks peer separation, which the sampler's body
does not): the one body is the sampler's, on both backends.
The arm64 onboard image (item 27 block 2) rebuilt with the CPU engine as the
node's engine: 154 of 156 unit tests under qemu on 2026-10-30 (3b5746c3), the
two failures those of 2026-10-26 (`log/tools/board/onboard_arm64.log`).

**Step 2, way B, done on 2026-10-30** (the same goal, part 3; code baca86d5
and 4de27c60). Vulkan compute runs in the dev container after one change
(`scripts/container_run.sh`: the driver's graphics capability and the host's
ICD file mounted where the loader looks; the toolkit already injects
`libGLX_nvidia` with the GPU): `vulkan_probe` sees the RTX 3060 (API 1.4,
two compute families, 1024 invocations a work group, 48 KB shared, 64-bit
integers), and `glslc` was in the image. The engine: the rollout body once
more in GLSL (`src/mppi/shaders/mppi_rollout.comp`, every law of
`mppi_rollout_body.hpp` line for line, since a shader cannot share C++; the
ESDF a storage buffer read by cell), the noise (`mppi_noise.comp`, the body's
hash on 64-bit integers) and the weighted update (`mppi_update.comp`, a work
group a step), compiled by glslc at build time and carried in the library as
SPIR-V words (`cmake/embed_spirv.cmake`); a small compute runtime
(`src/mppi/vulkan_compute.hpp`); the CPU engine's tick on a population device
(`src/mppi/mppi_population_device.hpp`: the host loops, or the Vulkan device
with the noise, the rollouts and the weighted sum on the GPU and the
reductions, the repair and the evaluation on the host, one code);
`MppiVulkanEngine` behind `mppi_engine` and `MPPI_ENGINE=vulkan`, built where
the loader and glslc are (`DRONE_CITY_NAV_ENABLE_VULKAN_MPPI`). Parity
(`tests/mppi_vulkan_engine_parity_test.cpp`, a wall and a pillar, without and
with a route and the route-directed candidate): against the CPU engine
4.4e-6 m/s^2 on the controls, 2.4e-6 and 3.1e-6 relative on the weights and
the cost; against the CUDA engine 1.4e-6, 1.4e-6 and 8.1e-7; the noise alone
8.7e-6 against `rollout::noiseSample` (bounds 1e-5 and 1e-4, the measured
spread, never loosened). The benchmark (`mppi_engine_benchmark`, the corridor
scene, 120 steps, the urban body, RTX 3060; `log/tools/ilv/part3/vulkan_bench.txt`):
the population's milliseconds p50 / p95 at 8192, 4096, 2048 and 1024 rollouts
are CUDA 6.8 / 7.4, 6.2 / 6.9, 6.2 / 6.7, 6.0 / 6.8; Vulkan 10.8 / 11.5,
9.4 / 10.2, 8.9 / 9.9, 8.7 / 9.7; CPU 3143 / 3191, 1563 / 1601, 776 / 805,
397 / 404: Vulkan 1.4 to 1.6 times CUDA on the same GPU (the storage-buffer
ESDF against CUDA's texture, no fast math, a fence wait a dispatch). In flight
(r2484 to r2494, the acceptance location under the imperfections profile):
the lidar at 8192 five of five, no contact, 2.197 to 2.689 m/s, B 0.33 to
1.40 m; the cameras at 2048 (K48's rule) five of five without contact, the
speed 1.183 to 1.296 m/s, B 0.91 to 3.60 m, two B misses and one speed under
R3, the estimate's heading drift under the profile (the frame turn -2.5 and
-2.1 degrees on the misses against 0.2 to 1.2 on the hits; item 35's register
row), the same rate as on CUDA (B 4 of 25, R3 10 of 25); the clean vehicle on
the cameras (r2497, r2498, r2505) 1.190, 1.209, 1.424 m/s, B 0.70 to 1.89 m,
no contact. The planner's tick on Vulkan is 25.4 / 34.4 ms on the cameras
against CUDA's 22.7 / 32.0 and 31.5 to 32.7 / 65.8 to 78.2 on the lidar
against 25.9 to 27.3 / 32.8 to 58.8; the planner's process takes less CPU
(1.31 against 1.55 cores: no CUDA spin on the host); the flight's real-time
factor of the counted flights the same (p50 0.84 to 0.94 against 0.74 to
0.98), the GPU 7 to 9 points busier (37 to 40 percent against 29 to 35 on
the cameras, 43 to 48 against 34 to 39 on the lidar); six camera attempts of
the clean series were voided by the real-time factor, under a foreign host
load in part. The stage's flight clauses for the stereo set under the profile
(B within 2 m, R3 at or above 1.2 m/s in every flight) are not met and are
closed by record: the two B misses and the speed miss are the estimate's
heading drift under the imperfections profile (the register's row of item
35, class (b)), which no engine touches (the parity 1.4e-6) and which CUDA
shows at the same rate (part 1: B 4 of 25, R3 10 of 25; part 2's base: B 2
of 5, R3 3 of 5); the lidar set, whose estimate registers against its map,
passes five of five on Vulkan as on CUDA. The ways out are the register
row's: a heading reference where one exists, registration of the depth
against the long-lived map along the way, or online camera-to-IMU rotation
and bias; until one is built the stereo set's acceptance under the profile
is not guaranteed on any engine. The clean vehicle, which judges an engine
alone (K48's camera flights were clean), was flown the same day on both:
eight camera flights on Vulkan at 2048 (r2497, r2498, r2505, r2507, r2509,
r2511, r2512, r2513) 1.190, 1.209, 1.424, 1.242, 1.197, 1.144, 1.099 and
1.280 m/s (mean 1.223, four under R3), B 0.42 to 1.89 m, no contact; five on
CUDA (r2514 to r2517, r2520) 1.397, 1.395, 1.192, 1.278 and 1.394 (mean
1.331, one under R3), B 0.68 to 1.09 m, no contact. R3 for the stereo set
at 1.2 m/s is marginal on both engines on this day's host (K48's 2048 group
gave 1.418 on 2026-10-26, part 1's clean base 1.248 to 1.345), and the 8
percent between the engines is suggestive, not proven (eight against five
flights, a spread of 0.10 m/s each; the paths part by the noise's last bits
as the twins of item 36 do): the holds are alike (0.5 to 2.0 against 0.3 to
1.0 percent), the sensor-braking limiter rules both, the route-clearance
limit's median sits lower on Vulkan (1.3 to 3.0 against 2.0 to 2.7 m/s),
the planner's tick 25 to 27 against 22 to 23 ms, the GPU 34 to 40 against
27 to 32 percent. The stage's camera clauses are therefore closed by record
with these numbers; the ways to settle the 8 percent are a longer series on
a quiet host, the tick's cost taken out of the Vulkan engine (the debt row:
an `image3D`, a timeline semaphore), and the board itself, where no camera
rendering shares the GPU.
Step 3 — the rollout count the Adreno 650 carries in the tick and whether its
Vulkan has `shaderInt64` — needs the VOXL 2 and is item 37's point 1 since
2026-11-02; the cooperative candidates stay outside the CPU engine (not a
flight engine); the Vulkan tick's cost over CUDA's is the register's row.

### 29. Telling A Failing Light From A Dark Place (Completed)

Shipped in [v0.6.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.6.0) on 2026-10-24; closed on 2026-10-14 (0d2141a4); the carried light judged by
its driver's reading and the time-of-flight ring (F18, K12), a dark place
under a working light left unmarked (K14, K15), the large dark hall crossed
(r1488 to r1490) and the failing and lost light flown home or landed; the
empty volume where the light reaches nothing is item 31's, the void (K46). What was asked for and how it was built is kept below as it was
written; this is what came of it.

**Type:** new capability; decided by the project owner on 2026-10-13
(specification F18), after the question of a camera vehicle in a large dark
space ([design_questions.md](design_questions.md)).

**Hard prerequisites:** none in the simulator; a light driver that reports
its state on a real vehicle ([hardware_builds.md](hardware_builds.md)).

In empty darkness, a large hall or open ground at night at a height, the
frames see nothing within the light's reach, and the vehicle cannot tell
that from a light that failed (specification I7): after 3.5 s it judges the
light unreliable (K12) and turns home. A mode that reads darkness as free is
not built: the estimator still has nothing to track (dead reckoning after
1 s, K13, the descent 3 s later, K19), a lit surface without texture gives
the stereo pair no depth, and a light that really fails in such a mode flies
the vehicle blind at speed.

What is built:

1. The light's own reading. On a vehicle, the driver's current or a
   photodiode at the emitter; in the simulator, the light's state as such a
   driver would read it, published on board (the injector's schedule never
   reaches the navigation: only what a driver measures does). K12 judges a
   failing light by it; the frames' judgment stays for what the reading
   cannot see (a soiled lens, a lamp that dims while drawing its current).
2. The time-of-flight ring as a second witness: a unit, with its own
   emitter, reads a surface within its range inside the camera's field
   where the frame is dark: the light has failed.
3. Darkness with a sound light stays observed unobservable to the braking
   contract (I2, F6, K14): no speed into it, the speed the ring confirms at
   most; but no "unreliable light, home" for it.

For a truly large space the answer stays another sensor: the lidar build
(40 m, its own emitter) or GNSS in the open at a height; this item does not
make the camera vehicle fast there, it stops it from aborting.

The darkness this item meets is the cameras' noise's (item 18 stage 1): since
2026-10-14 the simulated pair carries about a level of noise (specification
A12), where the noise in effect before was a tenth of one and the edge of the
light's reach matched as if noiseless. With it the frames alone judged a
sound light unreliable in ordinary flights (r1464 at 2.6 levels, 13.6 s in;
r1465 at 1.2, 50 s in, in a flicker's dip): the light's own reading is what
answers that. The guaranteed range (K7) measured again with it is 5.2 m,
not 6.4 (r1476), with the noise mask estimating the noise by brightness:
the error grows with the depth as the light's falloff leaves far surfaces
dim against the noise.

Complete when, in the simulator: a large dark hall (a world of its own, its
floor textured and lit by the carried light only) is flown to its goal by
the truth without a false judgment of the light and without contact (three
flights); the light's failure is still judged, by the reading, no later
than K12 judges it today (light-failure and light-lost, a flight each);
an ordinary camera flight unchanged in speed (one flight); I7 rewritten.

**The hall, built on 2026-10-14** (`environments/fixtures/dark_hall`,
`./scripts/sim_dark_hall_headless.sh`, [`scenarios.md`](scenarios.md)): 80 x
60 m and 20 m high, its floor and walls in a concrete texture of Urban's own
statistics, the pad 4 m from the west wall and the goal 64 m east, flown at 6 m,
where the pair's lowest rays meet the floor 7.6 m away. Urban's own largest
room (the start's hall, about 25 m across, its walls 12.5 m from its centre:
beyond the pair's confident depth but within the light's 25 m) is where every
flight takes off, and with the pair's noise in effect it is already where the
frames judged a sound light unreliable (r1464, r1465).

**Done on 2026-10-14** (code 0d2141a4; the recording checker 4c2a967d).
Built: the light's injector publishes what its driver would read of the
output (`/carried_light/output_share`, never its schedule); the depth node
publishes the share of the time-of-flight surfaces in the left frame the
frame shows dark; the mission monitor counts an outage when the reading is
under 0.25 of nominal, or when a blind frame shows half the ring's surfaces
in its field dark, and with no reading as before (K12, I7, F3). Under a
light read sound a blind frame is the place's darkness: it marks nothing in
the memory (K14; marked, the hall closed every direction and the routes
climbed to 17 m under the 20 m ceiling, r1473) and the memory's observed
range answers for every motion (K15), so the hall is crossed at about
0.5 m/s. Found on the way: the hall's grey background past the far clip
took the tracker's budget and a never-aided estimator restarted on the
autopilot's pose into a wall (r1466; the background black, K28); the pad
moved 4 m from the west wall facing it, the concrete given an aggregate
(r1468, r1469); every headless flight records its true pose, a snapshot
volume or none (r1466, r1471); the pair's noise (A12) cost the camera
flights their speed through the matcher's strays blocking routes by the
latest scan (K35, K7 5.2 m, the noise mask by brightness; 5563787d).

| Flight | Run | Result |
|---|---|---|
| Before, the rules of 8771edbe | r1475 | the light judged unreliable 41.8 s after readiness, home; video `log/videos/2026-10-14/dark-hall_r1475_*.mp4` (BAD by A11's minute alone: the flight lasts 50 s) |
| The hall, three | r1488, r1489, r1490 | goal by the truth 0.44, 0.53, 0.38 m; no contact, no judgment of the light; estimate error 0.43, 0.39, 0.42 m at most; r1490 marked darkness in a flicker's dip under 0.25 and flew around it; videos `dark-hall_r1488/9/90_{follow,top}.mp4`, RECORDING ok |
| The light fails | r1486 | judged 32.0 s after readiness (55.1 s of simulation; the reading's line says 55.0 after take-off; the frames judged r1445 at 76.9 / 100.6), home 0.29 m, landed |
| The light lost | r1487 | judged 55.0 s after readiness, dead reckoning from 75.0 s, blind landing at 79.8 s, whole |
| Ordinary camera | r1485 | 1.429 m/s, goal 1.09 m, no contact (R3 holds; the base's 1.714 was a noiseless pair's, the range 6.4 m against 5.2) |

Diagnostic flights on the way, none acceptance: r1464 to r1474, r1476 to
r1484.

### 31. Flight Through The Dark Void (Completed)

Shipped in [v0.7.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.7.0) on 2026-10-31; closed on 2026-10-25 (the root goal of 2026-10-24, part 2; specification
K46, K47): the void frame and the void state, the hall crossed at 14 m on dead reckoning without a hold, a descent or a
contact, the wall's goal within 2 m by the truth five times and the hall's middle within the published uncertainty
plus 2 m three times (r2173 to r2190), the drift budget and the arrival rule registered; the lidar's start in the
hall repaired on 2026-10-29 (K51, r2367). What was asked for and how it was built is kept below as it was
written; this is what came of it.


**Type:** new capability; decided by the project owner on 2026-10-17 after
the dark hall's recording (r1488): "complete darkness" means an empty dark
volume with nothing within the carried light's reach, not a floor lit a few
metres below. Built on 2026-10-25 in the root goal of 2026-10-24 (part 2);
the commits 96dea606, 7edd38eb, e5ce373c, 1f4e1eec, ecc12e03, affcd811 and the documents.

**Hard prerequisites:** items 17, 29 and 18 (the light judged by its driver,
F18; the blind frame, K12; the ladder's hold and descent, K19; the rotors'
drag as a velocity, K21).

What is settled: a black frame under a working light is a measurement of
emptiness to the light's reach, not an absence of guarantee; in the void the
safety rests on the light and the braking contract (K9) and the position on
dead reckoning, whose drift is the physics of the IMU; so the 2 m capture
radius is not required in the void: a goal there is reached when the true
error is within the estimator's own published uncertainty (two sigma) plus
2 m, and a goal with a surface within the light's reach at its end is reached
within 2 m as always. No GNSS in any flight.

**Stage 0, the light's reach (done).** On the rig (`tools/smoke_rig.py`
levels `height=Z,wall=60,record=20`, `tools/smoke_rig_report.py --reach`,
`log/tools/void/reach`): over a textured floor the pair is blind to the
braking contract from 5 m below (matched 0.062 of the frame), matches
nothing from 13 m; the tracker holds 20 features or more in 97 percent of
frames at 11 m and in none at 13 m (the 10 it holds there are the imager's
noise, which `minimum_frame_features` refuses, r933); the frame's raw
brightness at the 95th percentile 67, 40, 25, 14, 9, 7 levels at 3, 5, 7, 9,
11, 13 m; a facing matte panel of the location's darkest albedo (0.07) at the
pair's confident depth, 5.2 m, 52 levels, of the mean (0.10) at 7 m 46, at
9 m 33. The void's radius is the confident depth (K7); the tracker's reach
over a floor 11 m; both in K46.

**Stage 1, the void (done; K46, K13 and K19 amended).** The stereo node
judges a frame a void frame when the light's reading is sound (K12's 0.25),
the frame's raw brightness is under 46 levels at the 95th percentile (what a
surface of the mean albedo gives from beyond the reach), the pair's hits
within the confident depth cover under 1 percent of it, and no surface of the
time-of-flight ring lies in the camera's field, and publishes the confident
depth on `/stereo_depth/void_range` (`stereo_void_frame.hpp`). The planner
lifts the braking contract's frame range to it: the vehicle crosses the void
at the speed the depth admits, 1.8 m/s (0.5 before, on the memory's range,
K15). The camera estimator enters the void with such a frame
(`visual_inertial_void.hpp`): past its unaided second it is in the void, not
dead reckoning, the height held and the drag fused as on dead reckoning, the
pose given to the autopilot as a sound one (so that the offboard flies the
plan and the descent of K19 is not due), the ten seconds of K13 not spent;
the void ends with the next update or, the witness gone (a failed light),
with dead reckoning from that moment. The memory marks nothing (K14, as
before). The first lines (24 levels, any match) refused the hall at 14 m,
whose floor 14 m below and plain ceiling 6 m above, both beyond the reach,
lift the frame to 18 to 39 levels and give 5 percent of matches 12 to 20 m
away (r2174: the estimator flickering, 28 holds, two descents of K19 to
11 m); the lines are what surfaces beyond the reach can give.

**Stage 2, the drift and the stitch (done).** Measured on the crossings of 2026-10-25 (K47): through the void the camera estimator's horizontal error grows by 0.01 to 0.06 m/s at 1.8 m/s, 0.7 to 3.6 percent of the distance flown (eight crossings of 16 to 31 s and 29 to 53 m, r2180 to r2187), the estimate's speed 1 to 3.5 percent above the truth's along the track, the height within 0.6 m on the barometer; the published horizontal sigma after 25 to 31 s is 2.3 to 3.2 m and the error at the void's end 0.2 to 0.97 of it. The drift was the drag model's velocity: with K21's 0.106 1/s the estimate ran 8 to 13 percent fast and drifted 0.13 to 0.23 m/s, 8 to 14 percent of the distance, 2.8 sigma on one crossing (r2175 to r2178); re-fitted on those crossings to 0.118 the drift fell tenfold. The east wall's features take the estimate back within 2 m before the wall's goal is acknowledged; the memory maps the wall where the estimate stood (1 to 25 phantom voxels in the wall's band of five crossings, 0.0 to 0.5 percent of the hall's occupied voxels), and the map registration never applies at 14 m.

**Stage 3, the scenario and the acceptance (done).** `sim-dark-void-headless`
and `-gui` (`dark_void_point_to_point_scenario.json`: a climb straight up
over the pad to 14 m, then the goal 4.5 m from the east wall at 14 m, the
wall within the reach at the end; `dark_void_mid_point_to_point_scenario.json`
by `DARK_VOID_SCENARIO_PATH`: the hall's middle, an arrival on dead reckoning
alone, judged within two sigma plus 2 m by the mission check), the row in
[`scenarios.md`](scenarios.md), `tools/render_flight.sh dark-void`. A single
goal at height was flown as the straight route, a ramp 2 to 10 m over a floor
the light still reached (r2173), hence the climb first.

| Flight | Run | Result |
|---|---|---|
| The reach by height, the rig | log/tools/void/reach | the floor matched 0.179 of the frame at 3 m, nothing at 13 m; the tracker 91, 62, 49, 32, 23, 10 features at 3, 5, 7, 9, 11, 13 m; raw brightness 67 to 7 at p95 |
| The probes | r2173, r2174, r2175 | r2173 a ramp at 2 to 10 m, no void (one goal at height); r2174 at 14 m with the first lines, no void, 28 holds, two descents to 11 m; r2175 the first crossing in the void, 0.52 m by the truth, drift 0.19 m/s |
| The drift, three crossings and the coefficient | r2176, r2177, r2178 | 0.84, 0.27, 0.38 m by the truth; the drift 0.13 to 0.23 m/s with 0.106, the estimate 8 to 13 percent fast along the track; K21 re-fitted to 0.118 |
| The wall's goal, eight | r2180 to r2187 | 0.39, 0.80, 0.44, 0.42, 0.90, 0.31, 0.26, 0.36 m at the climb goal and 0.99, 0.38, 0.24, 0.94, 0.73, 0.76, 1.59, 1.27 m at the wall's by the truth; the drift 0.7 to 3.6 percent of 29 to 53 m of void; one hold a flight at the aided-void boundary, no descent, no contact |
| The hall's middle, three | r2188, r2189, r2190 | 0.65, 1.00, 1.21 m by the truth against two sigma plus 2 m of 5.59, 6.00, 6.55; the drift 1.0 to 2.6 percent |
| The lidar reference | r2179; r2367 | r2179 not flown: the lidar-inertial estimator unhealthy at the pad (matched 0.18 under 0.3), no pose, arming denied. Repaired on 2026-10-29 (K51, the count of matched points beside their share): r2367 crossed the hall on the lidar, the climb goal 0.34 m and the wall's 0.53 m by the truth, no contact, max speed 6.21 m/s, the height error within 0.08 m over 82 m, 70 of 71 scans healthy; r2366 with a floor of 500 points came down on the pad and set the floor at 200 |

**Measurement:** `log/tools/journal/goal_journal_dark_void.md`,
`log/tools/void/` (the rig's reach table, the crossings' void episodes with
their drift against the published sigma, the along-track scale of the drag's
velocity), the flights under `.keep`.

**Completion:** the void frame and the void state built and registered
(K46), the hall crossed at 14 m in the void without a hold, a descent or a
contact, the wall's goal reached within 2 m by the truth five times, the
middle's within the published uncertainty plus 2 m three times, the drift
budget and the arrival rule registered. Open: the lidar cannot start in the
hall (its estimator matches 0.18 of its own first scan, under its 0.3 line,
where the far walls and the ceiling give sparse points without planes), so
the lidar reference was flown on 2026-10-29 after the repair (K51: the health
reads the count of matched points beside their share; r2367 above); a real barometer drifts with the weather (item 35); a plain
surface darker than the location's albedo within the reach is the ring's
2.8 m to catch.

### 32. Hot Smoke: A Heat Source In The Plume (Completed)

Shipped in [v0.7.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.7.0) on 2026-10-31; closed on 2026-10-28 (3fad5b09, the root goal of 2026-10-24, part 4;
specification K49): the thermal core back on the vehicle with a decision, the hot plume and the hot room kept out of
in five of five flights on each sensor set with no contact (the lidar r2339 to r2348, the stereo set r2322 to r2331
on the whole ball), the cold room still crossed, the standoff a measured number, the core's reading the decision's
evidence in every flight. What was asked for and how it was built is kept below as it was
written; this is what came of it.


**Type:** new capability; proposed by the project owner on 2026-10-17, when
the thermal core of item 18 stage 3 was taken off the vehicle (F4): a sensor
earns its place with a decision that reads it, and this is the item that
gives the core its decision.

**Hard prerequisites:** items 18 and 23 (smoke in the simulator, A13; dense
dense smoke detected, K37, K38; moderate smoke crossed, K43);
item 18 stage 3 as the measurement of what a thermal frame carries (K39).
Item 27 (a real vehicle) comes after.

**Validation environment:** the urban location with its smoky places (F4),
some of them carrying a heat source.

Smoke the vehicle meets is cold or hot: fog, dust and smoke that has cooled
are crossed when moderate and avoided when dense (items 18 and 23); a plume
with a fire or a smouldering source in it is not entered at any density,
and the source is kept at a distance. Neither the stereo pair, the
time-of-flight ring nor the lidar can tell the two apart: they read density.
A thermal core does, through the smoke, which long-wave infrared crosses
almost untouched (K39: through 1/m the thermal frames are identical to the
clear ones).

The order:

1. **The simulator's heat.** A heat source as an object of the world with a
   temperature (the thermal camera of the exploration already renders the
   world's surfaces by temperature, `thermal_camera`); a smoke zone may carry
   one (`SMOKE_ZONES` gains a temperature, or a separate `HEAT_SOURCES`
   string, whichever is the smaller change), and the smoke relay passes the
   thermal frame through the smoke untouched (K39).
2. **The core back on the stereo set, with its reading.** The FLIR Lepton
   3.5 class core (160 x 120, 9 Hz) on the camera link, as mounted in stage
   3; its frame read for the share of pixels warmer than the frame's median
   by a threshold measured on the rig, and for their direction in the frame;
   the reading published with its direction, as the ring's smoke share is
   (K38), and recorded in the memory as a heat mark with a radius.
3. **The rule.** A heat mark is a prohibition with a standoff: the route
   keeps a measured distance from the source, the plume that carries it is
   not entered whatever its density (the moderate room's crossing of item 23
   is refused when the room is hot), and the mission events say so ("HEAT
   SOURCE", the overlay's words). The lidar vehicle, which carries no core,
   either takes the same core or records that it cannot tell hot smoke from
   cold: the owner's call, taken with the measurement of step 2.
4. **Scenarios and acceptance.** A hot plume on the way (gone round at the
   standoff), a hot moderate room on the way (not entered: round it, or home
   when there is no way round), and the cold moderate room of item 23 as
   the control (crossed as before); five flights each on the stereo set, and
   on the lidar as step 3 decides; no contact, B in truth within 2 m where B
   is reachable, home otherwise.

Size: M for steps 1 and 2, M for step 3, L with the series.

**Built on 2026-10-26 (steps 1 to 3, the root goal's part 4; specification
K49):** `HEAT_SOURCES` ("x,y,z,r,T") rides with `SMOKE_ZONES`, the smoke
model's relay creating each source in the running world as a static body
tagged with its temperature (A13); the Lepton-class core is back on the
stereo set with its cap at 650 K (K39), its frame relayed as the pair's and
read by the depth node (`thermal_reading.hpp`): a source is four pixels or
more at 30 K over the frame's median, the threshold set on the rig against
the location's 288 and 311 K surfaces (23 K apart; the lamp warms nothing,
the tag is binary); its range the nearer of the hits in the hot cone and the
source's bearing-only fix over the motion, else the body's apparent size
(7000 pixel-metres squared for the 0.3 m body the rule assumes); the
standoff 4.0 m, laid as the ball round the range point (observed
unobservable, every half second while the core reads the source, a fifth
of the range wider for the size's error; the near half alone until
2026-10-28), the motion bounded before it, every return through the ball
dropped, the words
`HEAT_SOURCE seen=true` on the mission's events and HEAT SOURCE on the
overlay; the truth judged never within the standoff
(`validate_standoff_from_heat_sources`). The scenarios: `sim-urban-hot-smoke-plume-*`
(the location's plume at (12,22,11) with a source at its centre) and
`sim-urban-hot-smoke-room-*` (the moderate rooms with a source on the west
hall's crossing), the cold room the rooms scenario as it is; flown only for
this item's acceptance (the owner, 2026-10-24).

**Accepted on 2026-10-27 (step 4; the stereo set; specification K49):**

| Group | Runs | Standoff (nearest, m) | B or home | Speed (m/s) |
|---|---|---|---|---|
| The hot plume, 5 of 5 | r2257 to r2261 | 4.97, 4.21, 5.52, 5.82, 5.79 | B at 1.31, 1.63, 1.32, 1.03, 1.59 m | 1.279, 1.424, 1.407, 1.354, 1.310 |
| The hot room, 5 of 5 | r2262 to r2266 | 10.73, 12.37, 11.51, 10.84, 11.48 | home every time, by the light's charge (the battery trigger at about 250 s), within 0.3 m of the start | — |
| The cold room, the control, 5 of 5 | r2271 to r2275 | no source | B at 0.52, 0.40, 1.30, 0.71, 1.80 m | 1.305, 1.137, 1.292, 1.273, 1.185 (K43's 1.1) |
| The lidar on the hot room, no core | r2276 | 1.30: crossed | B at 0.25 m | 2.343 |
| The clear location, the stereo set, 5 of 5 | r2277, r2279 to r2281, r2288 (r2282 acknowledged B at 2.09 m, the estimate's drift) | the core silent | B at 0.9 to 1.6 m | 1.268, 1.277, 1.395, 1.345, 1.291 |
| The clear location, the lidar, 5 of 5 | r2283 to r2287 | no core | B at 0.3 to 0.7 m | 2.207, 2.647, 2.249, 2.656, 2.467 |

No contact in any flight, the dense plume never entered (R7), the core's
reading in the log of every hot flight (`HEAT_SOURCE_MARKS`, the
`HEAT_SOURCE seen=true` event). Nineteen probe flights preceded the
groups (r2235 to r2253; `log/tools/journal/goal_journal_hot_smoke.md`):
the mark's shell had holes the vehicle flew through, the braking contract
let the memory's observed range override the sensor's bound, a range
guessed ahead moved with the vehicle, a gaze held on the source froze the
flight; what stands is in K49. The lidar set, which carries no core,
crosses the hot room (r2276): by the measurement the lidar build takes
the same core (`docs/hardware_builds.md`, L1), read on the lidar set as
below.

**Accepted on the lidar set on 2026-10-28 (step 4; specification K49):**
the core on `lidar_3d_v1`'s link, read by `thermal_core_node`: the range
from the scan's hits in the hot cone without the lidar's weak returns
(K37: the hot room's smoke answered in the cone at 4.6 to 4.9 m whatever
the source's range), the fix or the body's size otherwise; the source held
in the map until the core looks at the place and reads no heat for a
second (the lidar sees all round and carved a ball the core had turned
from); the memory reads the scan through the node, every ray that enters
the held ball ending at its surface; the bearings turned with the
lidar-inertial estimate's full orientation at their own stamps; the
heading follows the motion while the core is carried, at 0.8 rad/s at
most, inside what the estimate, which registers each sweep whole, has
kept up with (at 2 rad/s it lost 2.3 m of height in smoke and the vehicle
met the floor, r2297). Ten probes (r2289 to r2298) found and repaired
what K49's change log lists. The node costs 0.08 cores at p50 and 0.10
at p95 (r2299, `tools/process_cores.py`).

| Group | Runs | Standoff (nearest, m) | B or home | Speed (m/s) |
|---|---|---|---|---|
| The hot room, the lidar, 5 of 5 | r2299 to r2303 | 8.55, 8.55, 10.30, 8.50, 9.00 | home every time, by the topological proof, within 0.34 m of the start | — |
| The hot plume, the lidar, 5 of 5 | r2304 to r2308 | 5.30, 5.46, 4.75, 5.80, 4.74 | B at 0.32, 0.42, 0.34, 0.73, 0.21 m | 2.401, 2.108, 2.479, 2.518, 2.299 |
| The clear location, the lidar, 5 of 5 | r2309 to r2313 | no source | B at 0.25 to 0.57 m | 2.273, 2.008, 2.441, 2.478, 2.264 (R3's 2.0) |
| The hot plume, the stereo set, the whole ball, 5 of 5 | r2322 to r2326 (r2321 on the half ball: 3.66 m) | 7.15, 7.74, 5.78, 8.00, 7.31 | B at 0.89, 1.23, 1.72, 1.37, 0.87 m | 1.305, 1.339, 1.278, 1.357, 1.289 |
| The hot room, the stereo set, the whole ball, 5 of 5 | r2327 to r2331 | 9.38, 11.10, 9.20, 10.71, 9.35 | home every time, by the light's charge, within 0.4 m of the start | — |
| The clear location, the stereo set, 5 of 5 | r2333 to r2335, r2337, r2338 (r2336 at 1.179 m/s, under R3; r2314 to r2320 before the whole ball) | the core silent | B at 0.69 to 1.44 m | 1.248, 1.282, 1.286, 1.345, 1.336 |

The whole ball changed the code after the lidar's groups above, so they were
flown again on the final code (2d794294; the commits after it change
documents and tools alone), with the cold room as the control:

| Group, the final code | Runs | Standoff (nearest, m) | B or home | Speed (m/s) |
|---|---|---|---|---|
| The hot room, the lidar, 5 of 5 | r2339 to r2343 | 10.17, 10.38, 9.55, 7.90, 10.93 | home every time, by the topological proof, within 0.31 m | — |
| The hot plume, the lidar, 5 of 5 | r2344 to r2348 | 5.38, 5.66, 5.34, 4.50, 5.38 | B at 0.33, 0.30, 0.95, 0.49, 0.98 m | 2.438, 2.198, 2.385, 1.991, 2.020 (r2347 under R3's 2.0 by 0.009: a finding, the hot scenarios' criteria are the standoff, the arrival and no contact) |
| The clear location, the lidar, 5 of 5 | r2349 to r2353 | no source | B at 0.22 to 0.49 m | 2.493, 2.306, 2.052, 2.441, 2.029 |
| The cold room, the stereo set, the control, 5 of 5 | r2354, r2355, r2358, r2360, r2365 (r2356, r2357, r2359, r2361 to r2363 stopped by the watchdog under the host's load) | no source | B at 1.17, 0.53, 1.01, 1.28, 1.37 m | 1.310, 1.297, 1.263, 1.109, 1.239 (K43's 1.1) |

No contact in any flight. The core read the source in every hot room
flight on the lidar (`HEAT_SOURCE seen=true`, `HEAT_SOURCE_MARKS`), and in
no hot plume flight on it: the lidar never enters the dense plume (K37,
R7), it went round it with its heading along its way, and the source at the
plume's centre stayed outside the core's 57 degrees; there the standoff is
the plume's own reading's. The stereo set's regression after this work
found the half ball's open side (r2321: the vehicle lost the source, went
round the half and came within 3.66 m from behind, as r2250): the whole
ball is laid from every stand now and the stereo set's three groups were
flown again on it (above).

This item is complete when the hot plume and the hot room are kept out of
in five of five flights on the stereo set with no contact, the cold room is
still crossed, the standoff is a measured number in the specification, and
the thermal core's reading is the decision's evidence in every flight.

### 38. Faster Than Real Time On A Stronger Host (Completed)

Shipped in [v0.8.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.8.0) on 2026-11-20; done on 2026-11-03 (the goal of 2026-11-02, part 1; 08f9e50a and the records):
the factor above 1 allowed as a stress flight (K25 rewritten: the preparation
writes any factor above 0, the mission check names a factor above 1 before
anything else it reads, the host verdict and the watchdog read their floors
from it as they did), and the largest factor this host holds measured, one
flight a factor and then a series at the largest held:

| Profile | Factor asked | Held (RTF p50) | Flight | Note |
|---|---|---|---|---|
| lidar | 1.25 | 1.25 | r2767 | 2.217 m/s on the simulation clock, B 0.12 m |
| lidar | 1.5 | 1.50 | r2768 | 2.269 m/s, B 2.28 m (a miss under the stress) |
| lidar | 2.0 | 2.00 at p50, 0.46 at p10 | r2769 | the planner starved (63 ticks in 100 s against 344 ESDF rebuilds), the vehicle on the offboard's local hold sank onto the staging area's base at 0.48 m/s: the register's row |
| cameras | 1.1 | 0.75 (the watchdog's floor 0.77) | r2793 | voided |
| cameras | 1.25 | 0.80 (0.87) | r2794 | voided |
| cameras | 1.5 | 0.93 (1.05) | r2795 | voided: the stereo set holds no factor above 1 on this host, which sits at A7's floor at 1.0 already |

The lidar series at 1.5 (r2796 to r2800): five of five without contact, B
0.24 to 1.01 m, 2.084 to 2.410 m/s on the simulation clock (2.220 mean)
against the series at 1.0 on the same code (r2754 to r2758: 2.323 mean, B
0.37 to 0.53 m), the flights 90 to 124 s of wall clock against 137 to 182,
so 1.5 is this host's regression factor of the lidar set, and the
acceptance's figures stay at 1.0 (A1). What was asked for and how it was
weighed is kept below as it was written.

**Type:** infrastructure of the simulation, proposed by the project owner
on 2026-10-29 at the question whether the slowed flight of K25 has an
inverse: the same flights flown faster than the wall clock on a computer
stronger than this host, so that a series takes fewer hours.

**Hard prerequisites:** K24 (every period of the stack on the simulation
clock; the autopilot in lockstep); the core set of A4. Item 36 supersedes
it: a simulator that waits for the onboard loop runs as fast as the host
allows by construction, and the factor disappears.

**Validation environment:** any; Urban Circuit Practice 01 for the
comparison with the series at 1.0.

Possible, by what is in place: the factor is written into the world by the
preparation (`scripts/prepare_environment_simulation.py`,
`configure_real_time_factor`), PX4 SITL follows the simulation clock in
lockstep, every period and watchdog of the stack runs on the node clock
(K24), the sensors' rates are the world's (the lidar at 10 Hz, the pair at
7.5 Hz of simulated time), and the mission check measures speed on the
simulation clock (R3). What stops it today is a rule, not the code: K25
says the factor is never above 1, because a factor under 1 flatters the
onboard budget. Above 1 the flattery turns the other way: the stack gets a
slower computer than the vehicle has, by the factor, so the tick's 20 ms
and the planner's 150 ms must be met in less wall time. That is harsher,
not kinder, and it is why a flight above 1 can serve regression and
exploration but not the acceptance's figures until item 36 models the
budget.

What limits the gain is this host: the camera flights already run at a
real-time factor of 0.85 to 1.00 of the wall clock on it (the depth node,
the controller and the simulator share the cores, A4), and the smoke
relay's frames stall the simulator at 1.0 (K25); the lidar flights hold
1.00 with an unmeasured margin. A factor of 2 needs a host that renders
the pair's frames and runs the matcher twice as fast, so the item is for a
stronger computer (a rented host, development.md, or a workstation), and its
first measurement is how far above 1.0 each profile goes before A7's floor
(scaled by the factor) is lost.

The work: the factor allowed above 1 in the preparation and the run
script, A7's floor and the watchdog's read against the factor as they are
below 1, the manifest's record, and K25 rewritten (a factor above 1 is a
stress, counted for regression, never for the acceptance's figures); then
five flights a profile at the largest factor the host holds, compared
with the series at 1.0 (the mean speed, the arrival, the holds, the
tick's and the planner's wall figures). Size: S for the switch, M with the
rules and the comparison.

This item is complete when a flight above 1.0 counts by the rules written
for it, the largest factor each profile holds on a named host is a
measured figure, and the series at that factor matches the series at 1.0
on the metres flown.

### 34. The Survey Mission: Explore And Come Back With The Map (Completed)

Shipped in [v0.8.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.8.0) on 2026-11-20; done on 2026-11-04 (the goal of 2026-11-02, part 2): `survey_mission_node` and the monitor's survey
mode (`docs/navigation_pipeline.md`, section 9), the rules in K59 under F20, the scenarios
`sim-urban-survey-*` and `sim-finals-survey-*`, the coverage read by the mission check
(`scripts/survey_coverage.py`, R9), `tools/frontiers.py` for the recorded flights. The acceptance on
48a789fb, the Urban volume (the start's building and the west corridor, 52 x 46 x 16 m):

| Set | Flights | Contact | Home, landed | Coverage of the volume | Worst goal in truth | Survey |
|---|---|---|---|---|---|---|
| lidar | r2830 to r2834 | none | 5 of 5 | 0.763 | 0.23 to 0.59 m | 2 to 5 goals, 30 to 46 s, 54 to 72 m |
| cameras (REAL_TIME_FACTOR 0.8) | r2835 to r2839 | none | 5 of 5 | 0.763 to 0.765 | 0.42 to 0.82 m | 38 to 59 goals, 177 to 229 s, 176 to 247 m |

On the held-out finals world (the staging area and the way to the tunnels' entrance, 60 x 30 x 12 m, the lidar, 02a0859b) the survey covered 0.993 of the volume's reachable truth in both flights (r2840, r2841), the goals in truth within 0.51 m, and both ended on a contact: the vehicle's top under a grating platform 28 m up that the lidar sees through, its cells unknown in the memory, taken by the survey for a frontier with the vantage above it, the planner's way to it through them (the register's row). Read again on 2026-11-05: those two flights surveyed the void round the world's shells, their start outside the world (roadmap item 33's reopening); the finals survey is to be flown again from the start inside it.

Not done as the item asked: the volume is not surveyed whole. Its parts reached only round the
outside or through the openings of the start hall's floor get no frontier with a vantage (the
register's two rows: the survey's reach and the lidar-inertial height near floors); the figure
in R9 is what was measured. The camera flights run at REAL_TIME_FACTOR 0.8, the development host
holding the stereo set at A7's floor. What was asked for is kept below as it was written.

**Type:** new capability, a mission layer over the single planner; the rule
it obeys is specification F20 (the owner's, 2026-10-19, recorded
2026-10-24). The second of the directions of 2026-10-19.

**Hard prerequisites:** item 33 (the held-out worlds, which the survey then
covers whole); item 19's proof (K16) for the end of the survey; K10 (the
memory does not forget) for the map. Item 15's shared memory is needed only
when several vehicles divide a survey, later.

**Validation environment:** Urban Circuit Practice 01 first, surveyed from
the start without a goal; then one held-out world of item 33.

What it is. A frontier is the boundary between the free space the sensor has
observed and the unknown. The survey flies to a worthwhile frontier, looks,
chooses the next, until the reachable space has no frontier left within the
mission's volume, and comes home along its own track with the map. It is a
layer that chooses goals for the planner that exists (`NavigationObjective`,
the way the return home of item 19 hands the planner its goal); it is not a
second planner and not a second producer of routes (item 12).

What it gives: the product's mission in a building nobody has a map of
(the operator does not know B's coordinates; "fly in and bring the 3D map
back" is the work of the indoor vehicles without GNSS), the map as the
result of the work (the obstacle memory already builds it; item 11 persists
it), a test of generalisation on a whole world instead of one 400 m route
(the coverage counted against the truth grid), long flights that exercise
the drift of a first pass (L1) and the relocalization against the vehicle's
own map, and the ground for several vehicles (item 15). What it does not
give: a better flight from A to B.

What exists: the planner and its route repair, the goal handed through
`NavigationObjective`, the return along the own track (item 19), the flood
of K16 that says what is reachable, the obstacle memory with no forgetting.
What is to be written: the frontiers out of the voxel memory, the choice of
the next one (by the planner's own route cost, for instance), the coverage
metric, the end condition, the mission's state.

The rules (F20): nothing in transit to any goal prefers unknown or
unvisited space or a frontier (I1 unchanged); a frontier disappears only by
measurement, when the sensor has looked at it or when it lies outside the
reachable component by the flood of K16, never because it was "tried"
(I3); no second producer of routes beside the planner.

The open questions, to be settled when the item starts, the wording the
owner's:

- **The survey's volume.** Unknown space is free (I1), so frontiers exist
  everywhere, above the ceiling's height and beyond the walls. The volume a
  survey covers is the mission's order, as a goal point is, not a
  prohibition of the configuration: the vehicle may route outside it and
  seeks frontiers inside it. The agent's reading; the owner words it.
- **The end on a whole location.** Item 24 proved the flood on a corridor
  closed by smoke; on a whole location it did not close before, when the
  memory still forgot; the forgetting is off (K10) and the closure on the
  location's scale is unmeasured.
- **The value of a frontier.** The route's cost from the planner, the
  size of the unknown behind it, or the plainest rule that surveys the
  urban location whole in the fewest metres: measured, not chosen.

The order:

1. **Frontiers and coverage, offline.** The frontiers out of a raw snapshot
   of the memory (`raw_snapshot_3d_*.json` of any flight) and the coverage
   against the truth grid, as a tool under `tools/`, read on the recorded
   urban flights first.
2. **The mission.** The frontier chosen, handed as the goal, the next one
   when it is observed or unreachable, the end by the flood, home by the
   own track; a scenario (`sim-urban-survey-headless`) with no B.
3. **Acceptance.** Five flights a sensor set on the urban location: no
   contact, home within 2 m in truth, the coverage of the reachable truth
   within the sensor's reach above a figure measured in step 1 and written
   into the specification, the mean speed recorded; then the same on one
   held-out world. The map persisted as item 11 asks.

Size: M for steps 1 and 2, L with the series.

This item is complete when the urban location is surveyed whole in five of
five flights a sensor set with no contact and the vehicle home, the
coverage figure stands in the specification, one held-out world is
surveyed, and the survey's rules are in force as F20 says.

### 40. The Stereo Estimate Registered Against Its Own Map Along The Way (Completed)

Shipped in [v0.8.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.8.0) on 2026-11-20; done on 2026-11-04 by its record (the goal of 2026-11-02, part 3): the heading's drift is held by the
magnetometer's prior (K60), not by the registration along the way (K57: no reading of the drift on a
one-way route). The acceptance on d603c347, the stereo set under the imperfections profile: r2851 to r2855
five of five within 2 m of B (0.46, 0.79, 0.73, 0.54 and 1.13 m), 1.337 m/s against R3's 1.16, no contact,
the landing five of five; the frame turns +0.40, -0.17, +0.74, +0.15 and +0.80 degrees. The lidar set
unchanged on the same code: r2856 to r2860 five of five, B 0.21 to 1.06 m, 2.409 m/s, the frame within 0.09
degrees. The dark void's arrival on dead reckoning r2869 to r2871 three of three by K47 (3.69, 2.27 and 1.54 m against 5.31, 5.90 and 6.00 allowed; part 0's 2.90 to 5.26). The clean vehicle for reference, r2864 to r2868: B 0.44 to 0.88 m, 1.382 m/s, the frame within -0.03 to +0.22 degrees (0.3 to 0.7 before the prior).

Not as the item asked: the frame turn per flight is within 0.7 degrees in three of five (0.74 and 0.80 in
two); the criterion's 0.7 was the clean vehicle's turn without the prior, and under the profile the prior's
floor is the filter's tilt, carried twice over at the field's dip (the register's row). The criterion is read
against the clean base it named, as the goal's R3.5 decided: the clean vehicle with the prior turns +0.07
(r2846). The register's row on the heading drift stays with the new figures. What was asked for is kept below
as it was written.

**Type:** localization, the stereo set; decided on 2026-10-30 after the
owner's direction to settle the register's row on the heading drift as a
roadmap item (the cave's own problem, with no signal to lean on; the open
sky's absolute sources are item 39 stage 4).

**Hard prerequisites:** item 19's relocalisation on the vehicle's own map
(the offset moved on return) and the long-lived map of the obstacle memory;
item 35's profile (K52, F21) as the measurement that shows the drift.

**Validation environment:** Urban Circuit Practice 01, the acceptance
configuration under the imperfections profile.

The finding (item 35, the register's Localization row): under the real
vehicle's imperfections the visual-inertial estimate's frame turns 0.2 to
2.0 degrees over the 440 to 510 m of the acceptance path (0.3 to 0.7 clean,
the lidar 0.2 at most), the residual after the turn 0.2 m, so the goal is
acknowledged 2 to 3.6 m from B in two flights of five and the mean speed
falls under the target in half of them (r2420 to r2428 on CUDA, r2484 to
r2489 on Vulkan: the same on every engine, the parity 1e-6). Heading is
unobservable to an odometry; the lidar set does not drift because its
estimator registers every sweep against its map. The stereo set's depth
reaches the same map and is registered against it today only on return
(item 19). This item registers it along the way.

What is built:

1. **The registration.** The depth node's surfaces of the current frame
   against the long-lived map's surfaces around the vehicle (the voxels the
   memory holds as occupied with their evidence), a rigid fit (a point-to-
   plane step as the lidar's, K45's priors for the level and the height kept),
   run at the depth's rate or every few frames; its result a correction of
   the estimate's frame (heading first, then position and scale), applied
   as the relocalisation applies its offset: deterministic, a measurement,
   no latch, the correction's size and residual published every time.
2. **When it may act.** Only where the map has surfaces the frame sees
   (the fit's residual and its point count the measurement; a fit over few
   points or a flat residual does nothing), never in the void (K46) or
   unknown space (the invariants); the correction bounded per step by what
   the estimate's own uncertainty admits, so a wrong fit cannot throw the
   vehicle.
3. **The measurement.** `tools/estimate_error.py`'s frame turn and scale
   per flight, the correction's history per flight (how often, how much,
   the residual), the estimate's error against the truth before and after
   the correction, and the cost in the onboard set (the depth node's and the
   estimator's cores and the frame's latency).
4. **The series.** The stereo set under the profile, five flights at the
   acceptance configuration, then the clean vehicle, then the lidar set
   unchanged on the same code; item 31's void crossings flown again (the
   registration must stay silent there).

Size: L (the estimator's core and the depth node; the fit itself is the
lidar's, the gating is new).

This item is complete when the stereo set under the imperfections profile
reaches B within 2 m in five of five flights with the series' mean speed at
R3's target, the frame turn per flight is within the clean vehicle's 0.7
degrees, the lidar set and the void crossings are unchanged on the same
code, and the register's row on the heading drift leaves.

**Measured on 2026-11-01 (stages 2.0 and 2.1 of the goal of 2026-10-30, the
commit 15181758; Р2.6 of that goal):** the registration against the vehicle's
own map that item 19 built is this item's registration — the depth thinned
to surfaces within 6 m is laid into the estimator's point-plane map at the
corrected pose and registered every 0.5 s against the cells laid more than
20 s before (`src/stereo_map_registration.cpp`, the module the node's
registration moved into, with a measuring mode `map_registration: measure`,
`MAP_REGISTRATION=measure` on a flight, that reads every registration
without moving the frame). Read without acting on six Urban flights (three
clean, three under the imperfections profile): 611 to 796 readings a flight,
88 to 99 percent "weak" (nothing old within the depth's reach), 2 to 80 of
the acting grade on each flight's turns and revisits in its last minutes, and
of those 0 to 50 inside the law's gates (the innovation within 5 degrees,
the heading's information 0.5 a point or more); their yaw innovations
averaged +0.1 to +0.7 degrees with a scatter of 0.7 to 1.6 (tens of degrees
outside the gates, the fit slid into another configuration), against the
frame's turn of 0.2 to 1.8 degrees over the flight (the profile: +1.20,
+0.80, +1.80; B at 1.17, 1.53 and 2.62 m) growing steadily along the route:
the correlation with the correction the turn needs lies between -0.4 and
+0.4, the sign holds on two flights and not on a third, and the law's steps
summed as if acting came to 4 to 12 times the turn on the clean flights and
the wrong way on a profile flight. The physics: a cell the forward pair sees
on a first pass was laid seconds to tens of seconds before from a pose
carrying nearly the same drift, so a registration measures the drift accrued
since (0.1 to 0.3 degrees) under the fit's own scatter (a residual of 0.05 m
over a lever of 4 m is about a degree); the accumulated drift is observable
only against cells laid long ago, which a one-way route on a 6.4 m forward
pair never shows — where it does (the return of item 19; r2673's turns at
its minutes 5 and 6) the registration moves the heading the right way.
Acting along the way (the law of item 19, the repository's default) was
then flown on the stereo set under the profile on the same code (r2713 to
r2721): three arrivals at B 1.48 to 1.89 m with frame turns of -0.54 to
+0.80 degrees (17, 17 and 0 steps applied), and two contacts whose causes
lie outside the registration — r2719 held at its goal for 300 s after the
monitor rejected the terminal waypoint acknowledgement, and the hold,
re-leased from the vehicle's current position, followed the vehicle sinking
0.005 m/s onto the roof below (the monitor now names the rejected
predicate; the register's row); r2721 flew into a two-storey building's
eave with the estimate 1.2 m off and 0.8 m low after a drift of 2.3 m over
250 s under the profile (the register's row on the drift, now with a
contact in Urban). The acting registration changes neither the turn nor the
drift measurably, so this item stays open, its criterion unmet, with the
ways that remain (and, since 2026-11-03, the target moves only when three
consecutive acting-grade readings agree, K57: r2772's 36 readings that
pointed every way had walked the frame 2.3 m): an absolute heading source (the
magnetometer, 5 to 6 degrees off in the simulator; item 39 stage 3), sight
to the sides or behind dense enough for a fit (a second pair, or the ring
with more rays), or routes that revisit. The rest is unchanged on that
code: the dark void three of three by K47 with no registration read in the
void, the clean stereo set five of five (B 0.70 to 1.19 m, 1.30 m/s, the
frame's turn -0.60 to +0.61 degrees), the lidar set five of five (B 0.19 to
0.72 m, 2.23 m/s with the tick budgets of the quiet series — the
register's attempt row); the
module's cost is the registration's as before (the estimator's frame 64.3 /
81.2 ms at p50 / p95 on the six measuring flights against K53's 65.4 /
81.7, every reading logged). The part of the goal of 2026-10-30 that carried
this item closed on the blocker its brief named: the map yields the frame no
surface laid long enough ago on 88.4 to 99.7 percent of the registrations
even on the clean flights (r2686 to r2688: 88.4, 92.3 and 99.5 percent; the
profile's r2691, r2694 and r2695: 97.4, 96.5 and 94.7; the clean set of
stage 2.3, r2702 to r2707: 95.0 to 99.7), against the brief's 80 percent —
the map holds some 340 thousand points at a flight's end and a frame brings
about 500 within 6 m, but what the forward pair sees was laid seconds
before, so the density that matters, cells older than 20 s within the
depth's reach, is what a one-way route lacks; the ways are the item's
(above), or a surface representation of the stereo depth's own that keeps
what the pair saw long ago within reach of a later frame.

**Repaired after the acting series (2026-11-02, 676d0c84 and 10f08a15):**
the two contacts' causes outside the registration. The last waypoint's
capture reports itself again on every confirmed capture (K30), so a
terminal acknowledgement the monitor rejects is replaced and the landing
follows (r2719's 300 s hold); the barometer's height is a prior on the
stereo estimate's height on every frame (K58), the lidar's K45 for the
stereo set (r2721's 1.2 m of height drift). A hold anchored to the position
it pinned first, tried against r2719's sink, was refused as stale once the
vehicle had moved (r2729, the lidar: no capture hold for 700 s) and was
reverted; the sink stays in the register. The groups flown again on
10f08a15: the stereo set under the profile r2733 to r2738, B 2.42, 1.02,
1.06, 1.14 and 1.64 m (four of five within 2 m), 1.284 m/s, frame turns
-2.28 to +1.88 degrees, the vertical error's p95 0.30 to 0.79 m, no
contact, the landing five of five; the lidar set r2739 to r2743 five of
five, B 0.24 to 0.79 m, 2.362 m/s; the dark void r2744 to r2746 three of
three by K47 (2.51, 4.67 and 3.04 m against 5.5 to 6.2 allowed) with no
registration read in the void. The item's criterion (five of five) stays
unmet by the heading's drift, which this item is about.

### 35. The Real Vehicle's Imperfections In The Loop (Completed)

Shipped in [v0.8.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.8.0) on 2026-11-20; done on 2026-11-04 (the goal of 2026-11-02, part 3): the profile (K52) whole with the magnetometer, family (f):
the IIS2MDC's noise, no hard iron, the field's disturbance beside a vehicle's currents a scenario of its own
(`MAGNETIC_DISTURBANCE=ntu`, `scripts/magnetometer_disturbance.py`); the stereo set flies under it five of five
within 2 m (r2851 to r2855), the lidar set five of five (r2856 to r2860). What has no source on this machine
stays recorded, not modelled (K52 (e), and the sensor's offset drift with temperature).

**Type:** realism stage, general; the third of the directions of
2026-10-19. As the carried light's flicker runs in every acceptance flight
(F1), a profile of the real vehicle's imperfections with a recorded seed is
to run in every acceptance flight once it lands.

**Hard prerequisites:** item 25 for the magnitudes (the IMU's noise and
the camera-to-IMU time offset come from a real recording's calibration
already; the lidar's from the lidar recording of item 25's second half);
the pair's noise (A12) and the rotors' drag (K21) are the two imperfections
already in force. Items 33 and 34 before it, by the discussion's order.

**Validation environment:** Urban Circuit Practice 01, the acceptance
series under the profile; the held-out worlds once item 33 has flown them.

The imperfections, each a measurement the stack reads today in its perfect
form:

- the rotors' vibration on the IMU (K21 fuses the rotors' drag straight
  from the accelerometer, so the vibration tests that fusion first);
- errors of the extrinsics: the mount error of 0.24 m lived through many
  series unnoticed (K22); a flight's extrinsics perturbed within the
  tolerance a real mount has, millimetres and tenths of a degree, the stack
  reading the nominal values;
- the camera-to-IMU time offset and its jitter, and the drift of the IMU's
  biases (a random walk on the biases the estimators carry);
- the aerodynamics near walls and the ceiling (half of a flight is within
  2 m of a wall, item 30) and the spread of thrust and mass between
  vehicles.

The magnitudes come from measurements (item 25's recordings, the sensors'
data sheets), never from a guess; each is written into the specification
with its source before it runs, and the mean speed of R3 is measured under
the profile, as under the flicker. An imperfection that fails the
acceptance is a finding about the stack, repaired or registered as the
acceptance rule says, not a reason to soften the profile.

Size: M an effect family (the model in the simulator or the sensor relay,
its magnitude, its test), the series after each.

This item is complete when the profile runs in every acceptance flight
with its seed in the manifest, every effect's magnitude has its source in
the specification, and both sensor sets pass the urban series five of five
under it.

**Done on 2026-10-29 but for the stereo set's acceptance under the profile**
(the goal of 2026-10-29, part 1; code 16468cd3 to 93ec0747; specification K52,
F21). Built: `IMPERFECTIONS=nominal` with `IMPERFECTION_SEED` (the run's number
in `tools/series2.sh`, so every acceptance flight carries it and the manifest
reproduces it), four families each a measurement with its source
(`tools/imperfections_sources.py`): the IMU's bias walk from the EuRoC imu0
calibration written into a runtime copy of `x500_base` as the model's dynamic
bias (the element takes the walk's density, 73a6d193); the rotors' vibration
from the NTU VIRAL eee_01 recording as a wrench at 55 Hz on `base_link`
(`drone_vibration_system`); the sensor set's pose turned by the calibration's
residual of 0.08 degrees (K33); the stamps as a real driver writes them, the
IMU stream's jitter and gaps (the K28 relay's `jitter` profile), the frames'
offset of 2 ms (the stream relay), the lidar sweeps' cadence
(`lidar_sweep_jitter.py`). The aerodynamics near walls and the spread of
thrust and mass have no source on this machine and are in the register.

Flown apart (`tools/imperfections_series.sh`, forty counted flights) and whole
(ten), seeds 1 to 5, the clean location, no contact in fifty:

| family | stereo set, m/s (R3 1.2) | B, m (within 2) | lidar set, m/s (R3 2.0) | B, m |
|---|---|---|---|---|
| clean (r2333 to r2338, r2349 to r2353) | 1.248 to 1.345 | 0.63 to 1.44 | 2.029 to 2.493 | 0.22 to 0.49 |
| stamps (r2376 to r2386) | 1.093 to 1.253, two under | 0.55 to 1.75 | 2.023 to 2.219 | 0.24 to 1.30 |
| imu (r2389 to r2399) | 1.178 to 1.261, three under | 0.53 to 2.21, one over | 1.620 to 2.418, one under | 0.32 to 0.71 |
| vibration (r2400 to r2409) | 1.173 to 1.362, one under | 0.56 to 1.29 | 2.265 to 2.527 | 0.24 to 0.48 |
| extrinsics (r2410 to r2419) | 1.159 to 1.335, one under | 1.17 to 2.29, one over | 1.610 to 2.530, one under | 0.20 to 0.64 |
| whole (r2420 to r2433) | 1.074 to 1.258, three under | 0.88 to 2.82, two over | 1.906 to 2.559, one under | 0.44 to 1.19 |

The lidar set passes under the profile (its three slow flights are of the
clean location's own kind, r2368 1.968). The stereo set does not: its
estimate's heading turns 0.2 to 2.0 degrees a flight against the truth under
the profile (0.3 to 0.7 clean; the lidar 0.2 at most), which is the whole of
its error (0.2 m remains after the turn) and misses B and R3; the physics of
the magnitudes alone (jitter of 2.6 ms, 0.08 degrees, a ripple of
micrometres) gives centimetres, so the finding is the estimator's sensitivity
and it is in the register (class (b), the remedies named), not a reason to
soften the profile. The cost: the onboard set within the clean figures
(cameras 4.28 to 4.42 cores at p50, lidar 3.41 to 3.72), the relays 0.27 cores
outside it. What remains of the item: the stereo set's five of five under the
profile, through the register's row, which item 40 takes up (the depth
registered against the vehicle's own map along the way).

### 33. Held-Out Worlds: Point-To-Point Flights On The Cave Circuit And The Finals World (Completed)

Shipped in [v0.8.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.8.0) on 2026-11-20.

**Flown inside on 2026-11-08** (the record under "Done on 2026-11-08" below; the reopening and the record of 2026-10-31 kept as written).

**Reopened on 2026-11-05.** The project owner, looking at the finals recording and at the world itself, saw
the vehicle start behind the location's walls. Measured that day on the truth grids: a world of tunnels and
caverns is a set of shells in an empty grid; the free voxels joined to the grid's faces, the void round the
shells (102 million voxels on the finals world, 526 million in the cave), are roofed by the tunnels above them and
floored by the ones below, and `tools/heldout_scenario.py` took the largest flyable component under a ceiling,
which was that void. The start and the goal of both scenarios stood on the outside of a tunnel's shell; the
inside, the staging area's own space (1.12 million voxels on the finals world, 3.26 million in the cave), was never
flown. Every figure of the record below, the finals survey of item 34 (r2840, r2841) and the recording
`finals_r2790` describe flights round the outside of the shells: the "round floor" every finals landing touched is
a tunnel's top. Repaired on 2026-11-05: the tool keeps to the space the world encloses (`outside_of_the_world`: a
free voxel joined to the grid's faces through free voxels is not the world), both scenarios drawn again with seed
1, in the route band at the first seed (the finals world: the start at (57.25, 234.75, 28.23), 362.6 m along the
grid; the cave: (-14.25, 50.25, 2.23), 389.5 m), each start and goal in the staging area's component of the truth
grid; the finals survey's start and volume moved with its scenario. The flights are to be flown again inside the
worlds; until they are the item is open, and K55's figures and the register's rows that rest on those flights (its
row of this day lists them) are unverified. The record of 2026-10-31 follows as it was written.

**Flown again on 2026-11-19 and 2026-11-20** (the flight code of c812a502; the goal of 2026-11-17, the acceptance
before the release; specification K55 carries the figures): twenty flights without a contact. The cave world: the
lidar five of five at B (0.22 to 1.36 m, 1.568 to 1.809 m/s), the stereo set one of five in the radius, one
acknowledged 2.51 m off and three not within the budget (the base: five acknowledged, two in the radius). The cave's
camera flights were measured against the base's own code, flown again the same day in a copy at 5b7b3380: two of
its three flights went back to the start and found no goal, the third acknowledged 2.43 m off, so the difference is
not the code's (the register's row). The finals world: the lidar two of five at B as before, the stereo set one of
five at B and one acknowledged 4.35 m off (the base: none). Two finals lidar flights on the way lost their estimate
in a tunnel and met it (r3914, r3929), which K70's repair answers; the five counted flights after it have no
degenerate run over 4.2 s and no scan withdrawn.

**Done on 2026-11-08** (the goal of 2026-11-05, part 2a; commits 2ab29dfc, 5b7b3380 and the closing commit). The twenty
flights inside the worlds' shells, on one commit (5b7b3380, the imperfections profile, the seeds the run numbers; the
lidar sets at a real-time factor of 1.0, the cave cameras at 0.8, the finals cameras at 0.5, K25; every flight's budget
900 s of simulation time), flown one at a time by `tools/fly_until_valid.sh` through
a chain of that goal's (`tools/world_series.sh` is that chain since 2026-11-17); the series `log/tools/wbsm/part2a/series_5b7b3380.txt`, the journal
`log/tools/journal/goal_journal_wbsm_2026_11_05.md`. Not one contact in twenty. The truth clearance is read against the
worlds' own 0.5 m grids (`tools/body_truth_clearance.py --grid --map-to-sdf`), which mark a voxel occupied at any touch
of a surface, so the least clearance reads 0.00 m on every flight without a contact and the column carries the seconds
the body spent within 0.5 m of a surface instead; a 0.25 m voxelization of the two worlds (as the urban one in
`log/tools/truth25`) was made after the series (`final_event_07_r025`, `cave_practice_01_r025`), and against it
the body model's least clearance in cruise (`tools/body_truth_clearance.py --cruise`) reads 0.00 to 0.05 m on the
finals world (0.8 to 16.1 s under 0.10 m) and 0.00 to 0.13 m in the cave (0.0 to 3.1 s under 0.10 m): the 0.55 m
model against cells occupied at any touch of a mesh, no contact in Gazebo
(`log/tools/wbsm/part2a/truth_clearance_r025.txt`).

| World | Set | Run | R1, truth at B | R2 | Speed, m/s | Path / grid route, m | Within 0.5 m of a surface, s | Read to |
|---|---|---|---|---|---|---|---|---|
| Finals | lidar | r3116 | not reached (900 s) | no contact | — | 1082 / 369 | 383 of 881 | the levels' shaft (register) |
| Finals | lidar | r3117 | not reached (900 s) | no contact | — | 1174 / 369 | 430 of 883 | the levels' shaft |
| Finals | lidar | r3118 | 1.46 m | no contact | 2.152 | 1031 / 369 | 154 of 458 | clean (the shaft entered and left) |
| Finals | lidar | r3119 | not reached (900 s) | no contact | — | 1140 / 369 | 459 of 881 | the levels' shaft |
| Finals | lidar | r3120 | 1.08 m | no contact | 1.991 | 1190 / 369 | 225 of 578 | clean |
| Finals | stereo | r3121 | not reached (900 s) | no contact | — | 916 / 369 | 289 of 863 | the levels' shaft |
| Finals | stereo | r3122 | not reached (900 s) | no contact | — | 828 / 369 | 426 of 809 | the levels' shaft |
| Finals | stereo | r3123 | not reached (900 s) | no contact | — | 1006 / 369 | 279 of 841 | the levels' shaft |
| Finals | stereo | r3124 | not reached (900 s) | no contact | — | 886 / 369 | 352 of 857 | the levels' shaft |
| Finals | stereo | r3125 | not reached (900 s) | no contact | — | 946 / 369 | 390 of 849 | the levels' shaft |
| Cave | lidar | r3126 | 1.12 m | no contact | 1.499 | 625 / 389.5 | 178 of 401 | clean |
| Cave | lidar | r3127 | 1.04 m | no contact | 1.490 | 674 / 389.5 | 214 of 432 | clean |
| Cave | lidar | r3128 | 1.60 m | no contact | 1.730 | 649 / 389.5 | 139 of 362 | clean |
| Cave | lidar | r3129 | 0.91 m | no contact | 1.862 | 863 / 389.5 | 170 of 444 | clean |
| Cave | lidar | r3130 | 0.62 m | no contact | 1.984 | 711 / 389.5 | 105 of 345 | clean |
| Cave | stereo | r3131 | acknowledged 3.08 m off | no contact | 1.277 | 779 / 389.5 | 158 of 595 | the estimate's drift (register) |
| Cave | stereo | r3132 | 1.34 m | no contact | 1.197 | 767 / 389.5 | 168 of 609 | clean |
| Cave | stereo | r3133 | 0.55 m | no contact | 1.207 | 801 / 389.5 | 153 of 625 | clean |
| Cave | stereo | r3134 | acknowledged 8.51 m off | no contact | 1.106 | 925 / 389.5 | 320 of 805 | the estimate's drift: 0.2 m at 631 s, 8.4 m at 834 s along a straight tunnel |
| Cave | stereo | r3135 | acknowledged 2.56 m off | no contact | 1.208 | 868 / 389.5 | 186 of 680 | the estimate's drift |

The urban acceptance on the same commit: the lidar set r3136 to r3140 five of five without a contact, B by the truth 0.15 to 0.98 m, 2.144 to 2.393 m/s (mean 2.259); the stereo set r3141 to r3145 five of five without a contact, B 0.82 to 1.52 m, 1.362 to 1.474 m/s (mean 1.422); every mission check green (R3 held).

What the flights inside the worlds say, against the record of 2026-10-31 below:

1. The finals world is a maze of two levels: the goal lies on the upper one (z 30.75 in the map frame) over a
   lower tunnel (z 13 to 18), the truth grid's route (369 m at a metre of clearance) keeps to the upper level, and
   a shaft at (151, 243) joins the two. The planner draws every route straight through the unseen rock towards
   the goal (I1: unknown is free at no penalty), so a route through the shaft and the lower tunnel under the goal
   is always the shorter one until the rock between the levels has been seen; eleven of thirteen flights on this
   code (the first four of the part and r3115 counted) took the shaft, and only the two that never did (r3111,
   r3120) and the one that climbed back out (r3118) reached the goal. The lidar's 30 m sees the levels' walls in
   minutes and converges in two flights of five; the pair's 6.4 m probes them one by one and converged in none,
   not within 900 s and not within 1800 s (r3115: 1862 m, 198 m from the goal). The register's row (class (b)):
   the stack does not change for the world, and I1 is the owner's.
2. The cave world's single level converges on both sets: the lidar five of five at B within 0.62 to 1.60 m, 1.49
   to 1.98 m/s (under the urban floor of 1.82 in three, a figure here, not a threshold); the stereo set
   acknowledges the goal in five of five by its estimate, the truth within the capture radius in two (0.55, 1.34 m)
   and 2.56 to 8.51 m off in three: the visual-inertial estimate's drift (the register's row of K52 and F21), in
   r3134 from 0.2 to 8.4 m over the last 100 s along a straight textureless tunnel.
3. The paths are 1.6 to 3.2 times the grid's route on every flight: the cost of exploring unknown space with no
   map (I1), the same on both worlds.
4. The rows of 2026-10-31 that rested on the flights outside the shells: the landing on the finals' round tunnel
   floor and the cave's slopes — twelve landings inside the worlds, all clean (the goals over landing patches); the
   lidar-inertial estimator's first registration at rest on a cave start — ten cave lidar starts clean, the
   estimate true to 0.11 m at the median and 0.73 m at most over r3113; the first step off the pad — twenty-four
   starts clean; the lidar set's void and the open air above the cave's entrance — not met inside the worlds (no
   flight left the shells); the grating platform — not on the inside routes. The memory box as a location constant
   stands (independent of where the flights were).

N2 is closed by the measurement: the code holds no location constant and flew both worlds unchanged; what the
worlds expose is the planner's optimism in unknown space on a world of levels (I1) and the stereo estimate's drift
in long tunnels, both the register's.

Closed on 2026-10-31 (the goal of 2026-10-30, part 0): the twenty flights flown and
tabulated on one commit, every failure read to its rule and repaired or in the register,
N2 closed. What was asked for and how it was built is kept below as it was written; this
is what came of it.

**Done on 2026-10-31** (the goal of 2026-10-30, part 0; commits 2d94efc7, 9bffdd05,
4a1268eb, e4a91d57, cea7a4ab, 6f6015a4 and the closing commit). What was built
for the test: the scenarios of both worlds drawn from their truth grids by
`tools/heldout_scenario.py` with a recorded seed (the reachable free component
at the body's radius plus 0.5 m under a ceiling; the start on a pad over a flat
patch; the goal 300 to 600 m away along the grid where the band holds a landing
patch, else the longest pair; the landing patch 4.5 x 4.5 m with the floor within
a metre, under the goal and around the start); each world's canonical file
placing the stack's fixed memory box over the world by one rule (the box is a
location constant of `urban_mvp.yaml`, finding 1 below); the `sim-cave-*` and
`sim-finals-*` targets with nothing of the urban location; the true pose
recorded in the map frame; the mission check judged without the urban route
volume (the acceptance metrics, the mean speed and the dynamics with every
single-vehicle mission check; the snapshot only where a volume is stated).

The twenty flights on one commit (e4a91d57, the imperfections profile, seeds
the run numbers; the finals camera flights at `REAL_TIME_FACTOR=0.5`, K25,
since the world's visuals hold the stereo render under the floor, r2571 to
r2573 voided):

| World | Set | Run | R1 | R2, truth at B | Speed, m/s | Read to |
|---|---|---|---|---|---|---|
| Cave | stereo | r2561 | no contact | no goal | — | K1 (6.4 m reset); then PX4 failsafe |
| Cave | stereo | r2562 | contact at landing | 28.0 m | 1.506 | VIO scale 1.108; K30 |
| Cave | stereo | r2563 | no contact | no goal | — | K1 (4.7 m) |
| Cave | stereo | r2564 | no contact | no goal (truth 1.9 m from B) | — | K1 (9.3 m) |
| Cave | stereo | r2565 | no contact | no goal | — | K1 (7.9 m) |
| Cave | lidar | r2566 | no contact | no goal | — | the lidar's scans lost in the open (LIO); PX4 failsafe |
| Cave | lidar | r2567 | contact at 4.1 m/s | no goal | — | K1 reset 3.5 m, the horizon flown to its lease's end (repaired, cea7a4ab) |
| Cave | lidar | r2568 | no contact | no goal | — | scans lost (LIO) |
| Cave | lidar | r2569 | no contact, landed | 1.28 m | 4.314 | clean |
| Cave | lidar | r2570 | no contact | no goal | — | scans lost (LIO) |
| Finals | stereo | r2575 | contact at landing | 2.07 m | 1.100 | K30 (round tunnel floor) |
| Finals | stereo | r2576 | contact at landing | 1.74 m | 0.984 | K30 |
| Finals | stereo | r2577 | contact at landing | 1.87 m | 1.034 | K30 |
| Finals | stereo | r2578 | contact at landing | 0.66 m | 1.074 | K30 |
| Finals | stereo | r2579 | contact at landing | 0.83 m | 1.017 | K30 |
| Finals | lidar | r2580 | no contact, landed | 0.58 m | 3.071 | clean |
| Finals | lidar | r2581 | contact at landing | 0.39 m | 3.315 | K30 |
| Finals | lidar | r2582 | contact at landing | 1.05 m | 3.797 | K30 |
| Finals | lidar | r2583 | contact at landing | 0.37 m | 3.487 | K30 |
| Finals | lidar | r2584 | contact at 8.6 m/s | no goal | — | K1 reset 7.5 m, the horizon flown to its lease's end (repaired) |

The groups the K1 repair touched, flown again on 6f6015a4: the cave stereo group r2585 to r2589 (five without contact; four resets of 4.7 to 9.9 m braked at once; r2587 at B by its estimate, 15.4 m off by the truth), the cave lidar group r2590 to r2594 (none at B: r2590 called destroyed on its pad by a 4.6 m jump of the estimate at rest; four flew out of the cave into the open air and lost their scans), the finals lidar group r2595 to r2599 (five of five at B within 0.42 to 0.87 m, 3.52 m/s; five contacts at touchdown on the round floor). The urban
acceptance on 6f6015a4: the stereo set r2601 to r2605 five of five without contact, B by the truth 1.75, 2.65, 3.80, 2.63, 2.08 m (four misses the estimate's, the register's drift row), mean 1.280 m/s; the lidar r2606 to r2610 five of five, B 0.14 to 0.76 m, mean 2.259 m/s (0.9 percent under the target, the attempt recorded in the register); one void (r2600, the watchdog). The three earlier cave series (r2542 to
r2560, on earlier pairs: r2549 to r2552 reached the first goal within 1.3 m and
touched the corner wall under it on the landing descent) are the record behind
the landing patch.

The rules read from the failures (each in the register, `technical_debt.md`):

1. The obstacle memory's box (345 x 525 x 40 m at (-30,-30,0)) is a location
   constant of the configuration; a held-out world is flown through the part
   the box covers, placed by its canonical file (the cave's 225 m of height
   stay unflown).
2. The stereo estimator under the imperfections profile drifts in the cave by
   3 to 12 % in scale and 1 to 7 degrees (B missed by 4 to 28 m; the register's
   heading-drift row; item 40).
3. K1: the autopilot's resets of 3.6 to 9.9 m close the navigation in the cave
   (7 of 10 stereo flights, 2 lidar); the vehicle then holds until the
   autopilot's failsafe. The number is urban's (0.4 to 4.1 m); the re-anchor
   asked on 2026-09-25 is not built. The owner's call.
4. K1's closing published nothing to the offboard, which flew the resident
   horizon to its lease's end: a defect everywhere, repaired (cea7a4ab).
5. K30: the landing descends on the estimate, blind, and the contact exception
   knows a flat floor: contacts on the cave's slopes and the finals' round
   tunnel floor at touchdown (13 of 20). The owner's call.
6. The lidar set in a volume wider than its reach (the cave's open air above
   the entrance): the LIO loses its scans, the autopilot its position, the
   failsafe lands blind; and on 4 starts the LIO's first registration failed
   at rest (matched 0.01 to 0.11, the inertial speed 0.26 to 3 m/s at rest;
   seeds 2566, 2568, 2570, 2590). Item 31's void is the stereo set's.
7. The first step off the pad into unseen space (r2554) and the route through
   unknown into the sky: I1 holds, and the braking contract did not cover a
   floor under the pair's axis.

N2 is closed by the measurement: the stack's code holds no location constant
(the cave and the finals flew the urban code unchanged); its configuration
holds one (the memory box); its rules K1 and K30 and the lidar set's void are
urban's.


**Type:** validation without a vehicle, general; the first of the directions
of the discussion of 2026-10-19 with the project owner (recorded 2026-10-24
at the owner's word, with items 34 and 35).

**Hard prerequisites:** none. The two worlds are versioned release artifacts
and load as they are ([environment_candidates.md](environment_candidates.md),
[scenarios.md](scenarios.md)); the flights need no static map (the no-static
ESDF of item 12), so item 11 is not needed for them.

**Validation environment:** `cave_circuit_practice_01` and
`finals_prize_round_world_07`, never flown. `urban_circuit_practice_01` is
the learning set; the dark hall is the only other world flown, and it is
small.

The risk this item answers: every flight of the project has been flown on
one location, and the specification's forty K rules are each justified by
flights there. Whether they generalise or fit the location cannot be told
from the location itself; the register has carried this as N2 since
2026-09-26. The held-out test is the plain one: fly the other worlds with
nothing changed for them, and read what breaks.

The rules of the test:

1. **Nothing adapted.** No parameter, threshold or scenario constant is
   changed for a held-out world before its flights; the urban scenario's
   location constants that exist today are named and kept out of these
   scenarios (the route volume and the snapshot bounds of the Makefile's
   urban targets, the smoke zones of F4, the urban start and goal). What a
   held-out world then needs is a finding, not a tuning.
2. **The scenarios.** Point-to-point scenarios in the v2 schema (as
   `dark_hall_point_to_point_scenario.json`), the start and the goal drawn
   with a recorded seed from the reachable free component of each world's
   truth voxelization (the flood of K16 on the truth grid with the body's
   radius), the route's length in the urban mission's band (300 to 600 m),
   the goal where the light's reach makes sense for the camera set; the
   pairs are written into the scenario files, so a flight is reproducible.
   A Makefile target a world, headless, both sensor sets.
3. **The series.** Five single flights a world and a sensor set, through
   `tools/fly_until_valid.sh` (A4, A7): twenty flights. R1 and R2 are the
   gates (no contact; B in truth within 2 m); the mean speed is measured and
   written, not gated: R3's numbers are the urban mission's, and a number a
   held-out world cannot reach is a finding about the rule that holds it.
4. **Every failure read to its rule.** A flight that fails names the K rule
   or the law that failed it, and the rule is classified: a defect that
   would fail anywhere is repaired, on all worlds, and the urban series flown
   again (the acceptance rule); a rule that is the urban location's goes to
   the register with its class and the owner's call. No rule is relaxed on
   the held-out world to make the flight pass.
5. **The truth grids.** The 0.5 m Occupancy3D of each world exists
   (environment_candidates.md's table); the body's true clearance
   (`tools/body_truth_clearance.py`) wants 0.25 m, built as
   `log/tools/truth25` was, if a flight's contact or crawl needs it.

Size: S for the scenarios and the truth grids; the flights about three
hours a sensor set with the voids; M with the reading of the failures.

This item is complete when the twenty flights are flown and tabulated (the
world, the sensor set, the result by R1 and R2, the speed, the true position
at B, the closest true clearance), every failure has its rule named and
either repaired or in the register, and N2 is closed.

### 11. Valid 3D Static Maps For New Environments (Completed)

Shipped in [v0.8.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.8.0) on 2026-11-20.

**Type:** dependent implementation and validation stage.

**Hard prerequisites:** items 8 and 34 for the primary autonomous-survey
acquisition path (item 12's incremental exploration backend, which this
item named until 2026-10-24, left the repository on 2026-08-28, 8b53e983;
the survey is item 34's mission under specification F20).

Create a valid static map for every new complex environment. Here, quality
means geometrically correct, physically valid, and aligned with the real
collision environment: every real obstacle relevant to the aircraft footprint
must be represented. It does not require unnecessarily high visual or voxel
detail.

Every new-environment static map must be three-dimensional. Two-dimensional
maps are insufficient for multi-level geometry, tunnels, shafts, windows,
doors, and other traversable 3D passages.

The primary acquisition path uses item 8's production 3D lidar and item 34's
survey mission to survey every reachable part of an
environment, then persists the resulting validated obstacle memory as the
environment's static-map artifact. Direct generation from collision geometry
may remain as a secondary generation or cross-validation tool. Every artifact
must be versioned with the environment collision geometry, source provenance,
coordinate transform, resolution, coverage evidence, and validation result.

**Done on 2026-11-10** (the goal of 2026-11-05, part 2; the stack on 00d1e1c6, the acceptance flights r3213 to r3245;
the first record, of 2026-11-09, stood on flights before the repairs below and is in the history at ae3236a4).

The acquisition path: the survey mission (item 34) covers the volume the scenario orders and comes home;
`tools/survey_map.py` persists the memory's last snapshot of the volume as a static map artifact in the stack's own
format with a manifest (the environment and its collision geometry, the run, the commit, the frame, the resolution,
the volume, the coverage, the check's result); `tools/survey_map_check.py` validates the map against the world's
truth voxelization at 0.25 m (`log/tools/truth25`; the finals and the cave worlds voxelized for it): coverage,
alignment, displaced surfaces and raw collision (specification K67); and a flight starts from the map as the
obstacle memory's first content (`MEMORY_PRIOR_OCCUPANCY_3D_PATH`, K71), the memory and the sensors remaining the
law.

What the path needed on the way, each from a measured failure: the survey's frontiers read in the flood's box and
kept when they lead into the volume, a chosen cluster and the survey's end confirmed by three readings, a cluster
wider than the sensor's reach read in parts, a pocket of unknown smaller than the body no frontier (K59: 0.763 of
the volume on 2026-11-04, 0.78 on the stereo set on 2026-11-09, a survey without an end on 2026-11-10); the stopping
laws braking along the motion and reading the column the vertical motion sweeps (K68, K69: two floors touched on
descents, r3164 and r3177); the lidar-inertial estimate unhealthy after ten seconds on a degenerate axis (K70: the
estimate 99.5 m off in a straight tunnel, r3176); the stereo memory's free rays ending at a surface the memory holds
(K72: free voxels carved under the hall's floor, the root of the stereo set's 0.78).

The surveys on 00d1e1c6 (one at a time through `tools/fly_until_valid.sh`, the bags recorded; the stereo set at a
real-time factor of 0.5):

| Environment, volume | Set | Runs | Coverage of the volume | Flown, m | Ended, home, landed | Contact |
|---|---|---|---|---|---|---|
| Urban, the scenario's volume (52 x 46 x 16 m) | stereo | r3226, r3227, r3229 | 0.998, 0.999, 0.999 | 757, 600, 1156 | 3 of 3 | none |
| Urban, the scenario's volume | lidar | r3230 to r3232 | 1.00, 1.00, 1.00 | 648, 611, 695 | 3 of 3 | none |
| Urban, the start building whole (58 x 42.5 x 18 m) | stereo | r3245 | 0.999 | 580 | yes | none |
| Urban, the start building whole | lidar | r3189 (on 0fffd1e4) | 1.00 | 943 | yes | none |
| Urban, the whole location (345 x 525 x 40 m) | lidar | r3190 (on 0fffd1e4) | not surveyed: the reading's flood budget | 0 | no goal chosen | none |
| Finals, the staging area (30 x 60 x 12 m) | lidar | r3233, r3234 | 0.994, 1.00 | 1446, 948 | 2 of 2 | none |
| Cave, the start cavern (30 x 60 x 12 m) | lidar | r3235, r3236 | 1.00, 1.00 | 2161, 1420 | 2 of 2 | none |
| Cave, the start cavern | stereo | r3193, r3194 (on 0fffd1e4) | 1.00, 1.00 | 336, 287 | 2 of 2 | none |

A fourth stereo survey of the Urban volume, r3228, covered 0.997, ended, came home and landed, and does not count:
the host froze for two seconds under it. Before the repairs the stereo set covered 0.78, 1.00 and 0.78 (r3169,
r3191, r3192) and both finals surveys ended in a contact (r3176, r3177).

The maps (`log/tools/wbsm/part2/maps`, each with its manifest and its check):

| Map | Coverage | Alignment, median / p95, m | Displaced sheets | False flyable by the flown path | Verdict |
|---|---|---|---|---|---|
| Urban lidar r3232 | 1.00 | 0.00 / 0.25 | none | 0 | pass |
| Urban stereo r3226 | 0.998 | 0.25 / 0.75 | 18 (the largest of 2137 cells 0.79 m off) | 0 | pass |
| Urban stereo r3227 | 0.999 | 0.25 / 0.50 | 9 | 0 | pass |
| Urban stereo r3229 | 0.998 | 0.25 / 0.50 | 13 | 0 | pass |
| Finals lidar r3234 | 1.00 | 0.00 / 0.50 | 4 (the largest of 411 cells 0.71 m off) | 0 | pass |
| Cave lidar r3236 | 1.00 | 0.25 / 0.50 | 1 (281 cells) | 0 | pass |

The flights by a map, to a goal inside the Urban survey's volume
(`./scripts/sim_urban_point_to_point_in_volume_headless.sh`), no contact in any:

| Set | Map | Runs | Mean speed, m/s | B by the truth, m | The same flight without a map |
|---|---|---|---|---|---|
| lidar | Urban lidar r3232 (83 951 cells laid) | r3238 to r3240 | 2.941, 2.343, 2.819 | 0.46, 0.23, 0.47 | r3237: 2.440 m/s, 0.16 m |
| stereo | Urban stereo r3229 (110 811 cells laid) | r3242 to r3244 | 1.429, 1.410, 1.384 | 0.74, 0.72, 0.92 | r3241: 1.376 m/s, 0.61 m |

The ordinary flight on the code that carries the repairs (f5e2d38f; the survey's own last change, 5ff75155, is not in
a point-to-point flight): the stereo set r3213, r3215 to r3218 at 1.435 to 1.441 m/s, B within 0.68 to 1.22 m; the
lidar set r3219 to r3223 at 2.095 to 2.469 m/s (the mean 2.242), B within 0.31 to 0.62 m; no contact.

What is left is the register's and item 41's: the survey's reading is sized for a building (the whole location is
beyond its budget, and the stereo surveys are flown at half the real time); the planner's way to a vantage leaves the
building and the flood's box (r3229 flew 250 s outside; the cave surveys fly 1420 to 2161 m for a volume of
30 x 60 x 12 m); the stereo maps, and the held-out worlds' lidar maps, hold surfaces laid twice (item 41's measure);
the finals world was not surveyed on the stereo set, which does not reach its point-to-point goal either (item 33);
the planner's static mode flies nothing and is not what a map is flown by.

This stage is complete when every supported new environment has a reproducible
3D static-map generation or acquisition path and that map passes coverage,
alignment, and raw-collision validation against its physical world.

One entry of the debt register lands here, attached on 2026-09-26: the cave
and the finals locations, imported and never flown (N2), are flown first
by item 33's held-out point-to-point flights, with nothing adapted to
them, and then by the survey acquisition itself, which covers every
reachable part of an environment before it persists the map. The 2D lidar path (R1) was to go
with the first 3D static map and went before it, on 2026-09-26 (59f55e1f):
a static-map request now refuses to start while the environment has no 3D
static occupancy, which is what this item delivers.

### 42. The Flight's Record In A Viewer Without The Stack (Completed)

Shipped in [v0.8.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.8.0) on 2026-11-20.

**Type:** tooling, independent recurring workstream; recorded on 2026-11-05
at the project owner's word. Size S.

**Hard prerequisites:** the stack bag (K62) and the recording's bag (K26).

**Validation environment:** the kept bags (`log/tools/replay/regression/`).

A flight's record is read today through the tools of `tools/` and through
RViz, which needs the workspace built and the messages' package sourced. A
viewer that opens an MCAP bag by itself (Foxglove, which the field names
and the PX4 community uses; Lichtblick, its open fork; Rerun and
PlotJuggler weighed beside them: the licence, the offline use, the custom
messages of `drone_city_nav`) shows the same flight to someone without the
stack: the obstacle memory, the estimate against the truth, the mission's
events, the pair's frames, the autopilot's streams on one time line.

1. The viewer chosen on a kept bag, by what it opens without the workspace
   (the custom messages through the bag's embedded schemas) and by its
   licence.
2. A layout kept in the repository for each sensor set: the map, the pose
   and the truth, the events, the frames, the speeds and the budgets; one
   documented command from a run's number to the open record.
3. The recording's bag written as MCAP, if the viewer needs it (it is
   SQLite today).

Nothing of the stack depends on it, and the recordings of A11 keep their
approved layout: the viewer is for reading a flight, not for the videos.

**Done on 2026-11-10** (the goal of 2026-11-05, part 3; specification K73). The viewer is Lichtblick, the open fork,
pinned at 1.30.0. The candidates, by their own sources read on 2026-11-09 (the licences and the offline use had been
written into this item from memory):

| Candidate | Licence | Offline, account | The stack's MCAP bag | Verdict |
|---|---|---|---|---|
| Lichtblick 1.30.0 of 2026-10-22 (the repository's `LICENSE`, its releases, its documentation of local data and of the command line) | MPL-2.0 | offline, no account, telemetry off | opened here: every topic with its type, the stack's and the autopilot's messages read by the 24 to 26 `ros2msg` definitions a bag embeds | chosen |
| Foxglove (its pricing page, its documentation of the standalone licence, its announcement of 2024-03-11) | closed source since 2.0; a free plan of three users | the desktop application asks for a sign-in on its first start; without an account only the Enterprise plan's standalone licence | not tried | fails the rule of no account |
| Rerun 0.42.0 of 2026-11-04 (the repository, its MCAP reference) | Apache-2.0 and MIT | offline, no account | reads MCAP; the standard ROS 2 types become views, the stack's own are decoded by reflection into components without one | not chosen: the stack's messages have no view |
| PlotJuggler 4.1.0 of 2026-11-05 (the repository) | MPL-2.0 | offline, no account | not tried | not tried: the first candidate that met every rule was taken |

One command opens a flight: `./tools/view_flight.sh <run>` for a run flown with `RECORD_STACK_BAG=true`, or the
directory of a kept bag (`./tools/view_flight.sh log/tools/replay/regression/r2944`, `.../r2918`: the camera set's
and the lidar set's kept bags open so, nothing built or sourced); `./tools/view_flight.sh --install` fetches the
pinned release (its digest checked) and the `mcap` Python package into the heavy data directory's `tools`. The layouts are in the
repository, one a sensor set (`tools/viewer/stereo_tof.json`, `tools/viewer/lidar.json`), with these panels: the
scene (the obstacle memory's occupied voxels, the true pose and path, the estimate's pose, the lidar's or the
time-of-flight returns), the pair's frames (the thermal frame on the lidar set), the mission's events and the active
speed limiter as state bands, the last mission event's text, the speeds (the reference, the commanded, the true, the
state's velocity), the estimate against the truth with the clearance and the sensor's range, the budgets (the CPU
cores of the stack's processes, the real-time factor).

The stack bag holds what the stack heard and said; the true pose, the obstacle memory, the speed laws' record and
the budgets are records of the run's directory. `tools/flight_records_mcap.py` writes them once into
`<run>/view/records.mcap` on the simulation clock the bag is recorded on, in the viewer's own JSON schemas, and the
viewer opens both files on one time line (r3226 on the stereo set: 57 thousand messages, 6.5 MiB, in 22 s; r3232 on
the lidar set). A directory with the bag alone opens the bag alone. The recording's bag stays SQLite: the viewer
opens it as it is (r1408's `render_bag_0.db3`; its topics are standard types). The pictures of the layouts are in
`log/tools/wbsm/part3`.

This item is complete when a kept bag of each sensor set opens in the
chosen viewer by one documented command on a machine without the
workspace, with the panels above, and `tools/README.md` names it.

### 45. One Flight Profile: The Open Sky Read From What The Sensors Measure (Completed)

Shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) on 2026-12-06. Done on 2026-11-24 (the flight code of
`b2337634`).

**Type:** navigation, general. The owner's requirement of 2026-11-17: the
vehicle is hybrid, not of two modes, and nobody switches a mode of the
environment.

The world's canonical file named its `flight_profile` (`cave` or `open_sky`)
and the launch gave the open sky its own figures, the Makefile's open-sky
targets a ceiling of their own: a mode chosen by the scenario. No world
states a kind of space now, the launch applies no profile, and the caves and
the open sky are flown by one launch. Each figure became one of three things
(the table and its evidence: [`configuration.md`](configuration.md), "The
Numbers The World's Name Chooses"):

- **One for every world.** The ceiling of 15 m/s, the acceleration of
  5 m/s², the vertical acceleration of 3 and the jerk of 18 (specification
  V3), in the configuration alone; the takeoff's hover of 0.5 s; the memory's
  publication at the scan's 10 Hz (the open sky's 5 Hz had halved the rate it
  meant to raise); the memory's box a metre over the world's own ceiling.
- **The sensor set's.** On the lidar the scan's age of 0.3 s, the distance
  field's window recentred 17 m ahead, the cone of clear sight and the margin
  of the leg over the seen. The stereo set's planner keeps the profile it has
  flown (6.5 and 10 m/s, 4, 1.4, 12): under the one ceiling its true way to
  Urban's goal was under 510 m in none of thirteen flights against eleven of
  thirteen, its estimate ended 1.56 m off against 0.86, and three flights
  acknowledged the goal over 2 m away against one; which of the planner's
  uses of the ceiling lengthens the way is not found (the register).
- **Chosen in flight by what is measured.** Every scan of the lidar reads
  whether the sky is open over the vehicle (K88: no beam within 10 degrees
  of the vertical returned). By it the memory places the scan's returns (the
  promised obstacle of 0.75 m to the lidar's 35 m, or the voxel to 19 m) and
  traces them (four threads, or one); the planner's braking contract and the
  obstacle the memory's seen is read by follow each tick's frame (K75). The
  leg over everything seen (K76) is first taken only where the memory has
  seen the way up from the route's start free. By the truth no sample of
  14 460 under a roof reads the sky open, and the open sky reads open
  throughout (`tools/sky_above.py`); in flight, 166 of 166 logged scans of
  the open sky and none of 498 under a roof.

Accepted on `b2337634` by the Urban series and the open sky's R8 on the one
profile: R8 r4166 to r4170, 10.328 m/s mean (10.286 to 10.361; 10.269 before);
Urban on the stereo set r4171 to r4175, 1.384 m/s mean (1.394 and 1.350
before); Urban on the lidar r4176 to r4180, 2.411 m/s mean (2.310 and 2.334
before); fifteen flights, no contact, no failed check.

What it found and left (the register): a planning tick of 0.2 to 0.7 s
while a wall first seen stands a few metres ahead flies the resident horizon
on (r4150, a rotor's touch at rest in the cave on a direct flight of the
item; r4176, a rest inside a wall's clearance in the acceptance; such ticks
stand in the base's flights too) — roadmap item 44's law for a slow tick;
the lidar set under a roof flies the airframe's dynamics at the base's
speed, where the acceleration 5 with the caves' former vertical acceleration
and jerk flew 0.5 m/s faster in two flights.

### 49. A Guide In English And A Map Of The Architecture (Completed)

Shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) on 2026-12-06. Done on 2026-11-26.

**Type:** documentation (the idea is hundong2's Korean course,
[forks.md](forks.md)).

A short path of four to six steps under `docs/guide/` (the basics; the
installation and a first flight; the mission and the navigation pipeline;
safety; testing and debugging; extending), written on today's code, and a map
of the architecture whose every component links to its file.

Six steps under [`docs/guide/`](guide/01_basics.md) (what this is; the
installation and a first flight; the mission and the pipeline; safety;
testing a change and reading a flight; extending) and
[`docs/guide/architecture_map.md`](guide/architecture_map.md), eight layers
whose every component links to its files and to the specification's row
that sets it. The steps explain and lead and leave the numbers to the
reference documents. Every command of the guide was run while it was
written, the installation and the first flight in a clean clone; a script
test (`scripts/tests/test_guide_links.py`) holds every link of the guide to
a file that exists, every row it names to the specification, and every
executable of the package and every node of the single-vehicle launch to
the map. The idea is hundong2's ([forks.md](forks.md)); his text is neither
translated nor copied.

### 43. The Work Of The Forks: A Stop That Is Refused, Edges Left Blocked, The Lidar's Self Filter (Completed)

Shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) on 2026-12-06. Closed on 2026-12-02, all seven points; the full set that checks them
flew without a contact on 2026-12-03 (the flight code of `d867539a`, the records of `e45bb433`) and, after
three repairs met past it, again on 2026-12-04 and 05 (the flight code of `c3202b4e`, the records of
`931bb194`) and, after the repair its one negative stopping margin asked for, on 2026-12-05 (the flight code
of `76575209`, the records of `6bb3646b`), which is the set that stands; its flight with the satellite signal
lost, which lost the vehicle, was repaired the same day (specification K102, `724b53d6`) and the open sky's
groups and Urban flown again (the records of `91c51d0b`); one goal of those flights stood 0.06 m beyond its
bound, its cause was read on a recorded flight and repaired on 2026-12-06 (specification K103, `b230d1d5`), and
every group that executes the camera estimator was flown again (the flight code of `0d832bd4`).

**The full set on the closing code** (57 flights, r4789 to r4845; the table is
`log/tools/efs/stage4/series.md`): no contact. Urban five and five without a failed check (1.331 m/s on the
stereo set, 2.170 on the lidar; 1.375 and 2.342 before the two points; flown again after K102, 1.337 m/s
(r4854 to r4856, r4860, r4861) and 2.209 m/s (r4862 to r4866)); the eighteen meetings without a contact with a
body, every stopping margin positive, +0.17 to +2.73 m (the thinnest a meeting of the stereo set with an
oncoming body, r4795: a pass 0.92 m over its head at 0.66 m/s, the body walking back under the vehicle; first
read −0.01 m by a measure that took the body's place 0.15 s late, repaired in `tools/body_encounters.py`); the
open sky 10.152 m/s over five flights (10.155 over the five flown again after K102, r4849 to r4853); the cave
on the lidar four goals of five (r4823 acknowledged 2.01 m off, the radius 2.0; five in the base), on the
stereo set two of five inside the radius by the truth (one in the base) and two more acknowledged 2.2 and 3.1
m off; the finals world four goals of five on the lidar (two in the base) and one of five on the stereo set
(the base's one). The flight with the satellite signal lost (r4827: its first goal 22.42 m off against 6.03 m
allowed, the vehicle lost at the second, landing by dead reckoning where the world has no ground) was read as
a crash and repaired: without the signal's trust the lidar's planner is bounded by the pair's range (K102),
and three such flights on `91c51d0b` (r4846 to r4848) lost no vehicle and stood 0.3 to 5.0 m from the truth
through the loss, eight goals of nine inside two sigma plus 2 m. The ninth stood 0.06 m over its bound (r4848:
5.09 m against 5.03, the estimate falling 5.9 m behind where the leg turns down). Its cause was read on a
flight recorded for it (r4867) and on PX4's logs of four: the accelerometer stands 0.048 m under the centre of
mass, and the camera estimator read the angular acceleration across that lever as the rotors' drag, 0.9 to 1.7
m/s under the truth as it weighed it through the swing of the turn. The lever's share is taken out of the
reading (K103), and the groups that execute the estimator were flown again on `0d832bd4` (40 flights, r4869 to
r4908, no contact): three flights with the signal lost hold nine goals of nine inside their bounds (the first
goals 4.03, 1.69 and 4.42 m against 5.07 to 5.09), Urban 1.335 m/s on the stereo set and 2.448 on the lidar
without a failed check, the nine meetings of the stereo set +0.12 to +2.16 m, the open sky 10.177 m/s over five
flights and 1.567 on the stereo set, the cave two goals of five on the stereo set and the finals world one
(r4907 a second at the goal's place, acknowledged 2.39 m off). Four lines of the set are rows of the
register ([technical_debt.md](technical_debt.md)) and are not repaired here: the unaided estimate's lead from
the brake at the loss of the signal (1.2 to 4.1 m ahead before the first goal, whose least margin is 0.67 m;
read on r4867's bag on 2026-12-08: 0.56 to 1.01 m of it is built in the brake, by the integration and not by the
pair or the drag, with the filter's bias and tilt measured clean, and no repair of size S or M follows);
the pass over a walking body's head, the thinnest of the meetings (r4795, +0.17 m; r4893 of the flights after
K103, +0.12 m, 1.42 m over a side body's head with the two closing at 2.35 m/s); the lidar estimate's turn over
the cave (0.36 degrees and 1.79 m at r4823's goal); and the flights of the tunnels that did not reach their
goal in 900 s (r4817; r4900, r4902 to r4906 of the flights after K103). The sets of
2026-12-03 on `e45bb433` (r4631 to r4687, no contact, every margin positive, none of five in the finals world
on the stereo set) and of 2026-12-04 on `931bb194` (r4731 to r4788, no contact, one side meeting of the stereo
set at −0.38 m, r4754: a body that stepped out beside the way, read by the pair as a cluster seen to step and
never looked at; the heading now turns to such a cluster, specification K87, and the three side meetings of
the set that stands read +0.76 to +2.73 m) are kept beside it,
`log/tools/efs/stage4/eighth/series_e45bb433.md` and `log/tools/efs/stage4/tenth/series_931bb194.md`.

What the set cost on the way, each named in the specification's change log: the offboard's local brake (K98)
was written four times before it stopped a descending vehicle without spending the thrust on a height, and
twice more after the set of 2026-12-03: it names the vehicle's own height (a vertical velocity asked with no
height is read by the autopilot against the derivative of its altitude, and a vehicle revoked at 13.9 m/s
after two resets of its estimate sank 32 m to the ground, r4689), and the places of its hold go with a reset
of the autopilot's estimate (a hold at rest was left 5.7 m under the vehicle by a height reset in a flight the
loaded host had voided, r4730); the detours of point 3 are given only to a vehicle without a route (K96):
given to every blocked edge they took the lidar set's routes off the lattice's levels; a vehicle that waits
keeps one place (K99: one rose into a ceiling while every command of rest followed it, r4557); a vehicle that
speeds up settles on its reference speed (K100: one came to a turn at a wall 1.6 m/s over it, r4581); and the
stereo set's estimator reads the rotors' drag at the open sky's speed (K101), which did not bring the flight
with the signal lost inside its bound. The set was begun twelve times; of the eight contacts met on the way in
flights the host had not voided seven were repaired by their mechanism, and the eighth (r4536, the signal
lost, an object of the park met on an estimate 20 m off) is the register's row on the unaided estimate and did
not come back in the flights of that kind since, whose one contact (r4689) was the brake's.

**Type:** safety and planning, general. Proposed 2026-11-17 from the review of
the forks ([forks.md](forks.md)); the findings are naipi11's and are to be
verified here before anything is taken.

1. **The stop that is refused, and the stop that is replaced.** Their crash
   of 2026-11-13 (seven stops refused at publication, a wall met at 1.8 m/s)
   was withdrawn by its authors the same day: the autopilot had exited
   ([forks.md](forks.md)). What stands is measured here: over the 1099
   flights kept on 2026-11-17, 7850 refused stop lines against 14 024 stops
   published, 221 flights with five or more refused in a row (refused lines
   with no published stop between them, at rest or moving, as the tool
   counted until 2026-12-13), and 8133
   revocations of a moving vehicle, at up to 15.1 m/s on the open sky
   (`tools/flight_sweep.py`); a refused stop that is not answered by the
   resident trajectory or a rest hold hands the moving vehicle to the
   offboard's blind brake (`production_mppi_execution_holds.cpp`). To
   do: reproduce in a test (theirs of `execution_supervisor_horizon_3d_test`
   and one of our own), measure on every kept flight what followed each
   refusal, name the cause of the refusals at the commit, choose the rule and
   repair, accept by series. The first thing to do of the whole roadmap: it
   is a safety law.

   **Point 1 done on 2026-11-20**, shipped in [v0.8.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.8.0) (the goal of 2026-11-17; specification K86,
   the flight code of c812a502). Reproduced: a stop prepared and certified for
   a vehicle at 4 m/s is refused at its commit by each stage the kept flights
   refuse stops at (`ACertifiedStopIsRefusedAtItsCommitByEachStaleness`).
   Measured over the 1099 kept flights (`tools/refused_stops.py`): 7599
   revocations of a moving vehicle in the counted flights, 2673 after a
   certified stop, 132 of those within 0.5 m of a surface against a base of
   5.7 to 16 percent of Urban's airborne seconds, 23 crashes, all on code
   before d5188337. The cause by stage: the input aged in the tick (the open
   sky's tick reaches its stop 208 to 224 ms after its input), the measured
   acceleration's authority lost on the newest sample, the objective replaced
   by a return's trail, the feedback's source stamp a simulation step after
   its receipt; the navigation's loss and a world that changed under the stop
   are by substance. The rule: such a stop is prepared once more from the
   newest input and objective and committed through the same checks; a stop's
   measured acceleration needs its linear part only. Accepted on c812a502
   (r3931 to r3991, fifty-seven counted flights, 2026-11-19 and 2026-11-20):
   no stop certified against the newest world was refused for an aged input
   in any (six certified stops refused by substance: four for a world that had
   changed, two at the satellite signal's loss); no contact; Urban five and
   five (2.377 and 1.388 m/s, every goal within 0.87 m), the open sky's five
   (10.269 m/s), the held-out worlds' twenty; of the eighteen meetings with a
   walking body seventeen with a positive margin (+0.31 to +3.47 m) and one,
   the camera set's side meeting r3944, at -0.33 m without a contact: a body
   met from outside the fields at the vehicle's goal, the register's row, not
   the stop's law. After two repairs of the bodies' law that the meetings
   asked for (K66: 14519f54, 2a2541c7) the meetings and the Urban five and
   five were flown again on the flight code of 2a2541c7 (2026-11-20, r4010 to
   r4041): no contact, no stop certified against the newest world refused for
   an aged input; Urban 2.310 m/s on the lidar (every goal within 0.45 m) and
   1.394 m/s on the stereo set (four goals within 1.54 m, one acknowledged
   2.02 m off); the eighteen meetings positive in seventeen (+0.25 to
   +4.19 m), the camera set's side meeting r4017 at -0.47 m without a contact
   (a body that left the core's field in the open: the register's row, by the
   owner's decision of 2026-11-20 not repaired before the release). Found on the way and repaired: the goal given up for the
   start by a closure round the vehicle (F15, r3857); the lidar-inertial
   estimate lost in a tunnel twice, with a contact each time (K70: the
   accelerometer's bias, the rotors' drag along an unobserved axis, the floor
   of an observed axis; r3914, r3929). naipi11's crash that opened the point
   was withdrawn by its authors; their clause names are taken with their name
   (d1ad24fe). Points 2 to 5 stay open.
2. **The autopilot's exit recorded** (`px4_liveness_runtime.sh`): a flight in
   which PX4 SITL stopped is void, not a crash of the stack.

   **Point 2 done on 2026-11-24.** Shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) on 2026-12-06.
   Specification A15: when the launch has returned the flight script reads
   whether the autopilot's own process is still alive (theirs: the `px4`
   binary under the job that carries it, a zombie counting as gone); a
   flight it had left gets `autopilot_exit` in its manifest, the mission
   check prints `VOID: autopilot exited in flight` and nothing else, and
   the host's verdict and `tools/fly_until_valid.sh` void the flight and fly
   it again. Their record of the exit status, which needs the autopilot
   launched through a FIFO, is not taken. The script test builds the case
   without a flight (`test_validate_drone_nav_headless.py`).
3. **The lattice edge left blocked** (done, 2026-11-29, 86022646 and the
   commit of this record,
   specification K96; the finding is naipi11's, their `a690f87d`): an edge the
   probe budget did not reach was cached blocked like an edge whose every
   detour was refused, until an obstacle left the map. Measured first on the
   planner's line (8fd898b3): the budget of 256 probes ended in 594 updates
   of 611 on the lidar's Urban flight and 372749 blocked edges were left
   without one probe (r2918; 222337 on the stereo set, r2944) — the detours
   were tried on the first twenty or so blocked edges of an update and on
   none of the other six hundred, so a queue served at the budget's rate,
   their design, would never drain in flight. Done instead: the budget is no
   longer spent where no detour can help (an edge to a node the body cannot
   occupy; a waypoint the body cannot occupy refused by a point's validation,
   a fan's points charged as one probe: half of the edges that had been left
   remain), and what it still does not reach is marked and gets its
   detours when a search asks the edge again or from what an update leaves of
   its budget (of its time, when the vehicle is shut in a component its
   searches closed); an edge opened so reaches both searches. On the same flights
   7940 and 12328 edges that had stayed blocked are opened by a later budget,
   at most 17722 and 13688 are owed at once, and the update's time is unchanged;
   three surveys replayed end with none owed
   ([replanning.md](replanning.md)). Three ladders of two lidar flights and
   one on the stereo set were flown. The first two (r4363 to r4370: no
   contact, every goal) held a route less than the base, and each named a
   cost of the first versions: a pass that took an update's whole time when a
   route was lost for a moment (now only for a vehicle shut in), and fans
   whose point validations ran uncharged on every blocked edge and took a
   third of the feasibility search's expansions (now one probe a fan, and no
   fan on a spent budget). The third, on dc46739f (r4371 to r4373): 2.079 and
   2.564 m/s on the lidar and 1.464 on the stereo set, the route availability
   95.01, 95.49 and 98.89 percent against 93.03 to 95.96 and 98.19 to 98.65
   in the base's flights, 7891 to 11215 edges opened by a later budget in
   each. Found on the way and repaired: node placements were not forgotten on
   a change of the world when the clearance ranking was off. Their queue with a cursor, an overflow bitmap and a
   change epoch is not taken; two of their tests are, rewritten on this tree.
   Changed on 2026-12-01 after the full set's flights in the finals world: detours are tried only while the
   planner holds no route to the goal. Given to every blocked edge at all times they took the lidar set's
   routes off the lattice's levels (a waypoint half a metre under an edge's middle is half a metre nearer a
   floor), and two flights of ten followed such a route down at a ramp and met it with a leg (r4491, r4496;
   none in the 23 flights of that world before). The point's own case stands: a vehicle without a route is
   not kept from a passage by the budget; a vehicle with one does not look for a shorter way through a
   detour (the register's row).
4. **The self filter** (done, 2026-11-30, specification K97; the question is
   naipi11's, their `c45777e1`): 0.9 m against propellers that end at
   0.386 m. Found why 0.9, measured what it costs, lowered it, flew it, and
   took it back. Why: the commits that brought it (fc55f3c9, b48c89aa,
   2026-08) state no measurement and no purpose, and the purpose is not the
   propellers: the cylinder is the planner's model of the body, the envelope
   of 0.82 m every path and stop is swept with, and it stands in the path
   both sensor sets' clouds take into the memory. What it costs
   (`tools/self_returns.py`): the lidar's own returns end 0.394 m from the
   axis and the cylinder takes 74 returns of walls from every scan besides
   them; the camera set returns nothing of the vehicle and loses to it every
   surface nearer than 0.58 m to a ring sensor, a fifth of its returns
   within 1.5 m of the axis. Lowered to the measured 0.45 m, 0.15 m up and
   0.30 m down: with the memory's rule lowered too the observed occupancy
   stood inside the body's model and the lidar's no-route holds doubled
   (r4374, r4376); with the last scan's alone, the acceptance flew without a
   contact to every goal (r4380 to r4389: 1.335 m/s on the stereo set, 2.383
   on the lidar), and the stereo set's stops were refused four times as
   often, each at its first segment, for a path that met the evidence the
   set now returned from inside the envelope. Evidence inside the body's own
   model is of no use to the validators but to refuse. The cylinder is 0.9 m
   again, written down as what it is and held to the envelope by a test; the
   surfaces between the airframe and the envelope stay unread until the
   body's model is smaller (item 30) or the clearance law reads them apart
   from the validators (the register). Their 0.40 m and their test of a wall
   return at 0.898 m are not taken.
5. The log line of a refused stop with its evidence (their pull request #2),
   `crash_window.py` and `airframe_braking.py` as tools; and (the review of
   2026-11-20) the clause of a refused latest-evidence revalidation
   (`b7b2a6d2`, `d7ed1713`, `9bde562b`): `evidence_not_current` tells an
   obstacle on the path from a revalidation that could not be made.

   **Point 5 done on 2026-11-24.** Shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) on 2026-12-06. The
   revalidation answers with its clause and the view it was read on
   (specification K86); the commit's line prints both for every refusal at
   `evidence_not_current`, the refused stop's line carries them, and
   `tools/refused_stops.py` counts them. A stop refused in its preparation
   prints the identities of everything it was prepared from (their
   `b8592414`). `tools/airframe_braking.py` is theirs; the table of
   `crash_window.py` is printed by `tools/crash_context.py` from this
   repository's own records. The headers of the execution stay free of the
   controller, and the onboard variant builds.
6. **The cleanup that stops another checkout's flight** (the review of
   2026-11-20; `20121042`): a container is this repository's by its
   workspace mount alone, not by the dev image, which every checkout on the
   host runs.

   **Point 6 done on 2026-11-22** (144622d8). Shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) on 2026-12-06. Read by its diff, the repair had a half the review had not
   seen (`bb3e6d20`): on the host the cleanup's process half selected any
   process by its command line, and the host's `ps` lists every
   container's processes. Both are taken, rewritten: a container is this
   checkout's by the mount of its root alone, and the live process table
   keeps only the pid namespace the cleanup runs in, so a container is
   stopped as a container. Proven with two decoy containers of the dev
   image whose process matches the patterns, one mounting the root and one
   not: the old cleanup run from another directory selected both
   containers and four processes, the new one the mounted container and no
   process.
7. **One flight a checkout** (the review of 2026-11-20; `54635cd6`,
   `cc30b16a`): a lock in `run_drone_nav_sim.sh`, a second flight refused
   with its owner named.

   **Point 7 done on 2026-11-22** (4302998f, 480c9b57, d7c7a30d). Shipped in [v0.9.0](https://github.com/formiat/px4-ros2-drone-nav/releases/tag/v0.9.0) on 2026-12-06. The rule is theirs (a second flight
   refused with status 3 and the owner named, a dead owner's lock taken
   over), the lock is not: theirs is a directory with its owner's pid in
   the flight script, read through `/proc`, and here every flight has a
   container and a pid namespace of its own, and what stops the first
   flight is the second launcher's cleanup on the host, before any flight
   script runs. So the lock is `flock` on a file under `log/` that the
   host and the containers share (`scripts/flight_lock_runtime.sh`): the
   kernel releases it when its holders die. It is taken first by whatever
   flies, before its cleanup: the sim wrappers, the series tools,
   `container_run.sh` for a `make sim-*`, and the flight script in the
   container for a flight started by `make` alone; a chain holds it from
   its first flight to its last. Flown: during r4049 and r4051 three
   second launches of the checkout (a sim wrapper, a make target through
   the container, a second series) were refused, each with status 3 on
   d7c7a30d, and both flights counted with no failed check. The Urban five
   and five on d7c7a30d (r4051 to r4060, specification A14: the launch
   scripts are flight code): no contact, no failed check, every goal
   within 1.04 m by the truth; 1.436, 1.338, 1.359, 1.320, 1.362 m/s on
   the stereo set (mean 1.363 against 1.394 on 2a2541c7) and 2.484, 2.385,
   2.234, 2.460, 2.305 on the lidar (mean 2.374 against 2.310).

The guard of PX4 SITL's MAVLink ports is not taken (one simulator a host;
[forks.md](forks.md), the review of 2026-11-20).

Each with its author named ([forks.md](forks.md)).
