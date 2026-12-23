# Forks And Mentions

What others do with this repository. The owner's rule of 2026-11-17: the forks
of `formiat/px4-ros2-drone-nav`, the copies that are not GitHub forks, and the
publications about the repository or its forks are looked at once a week;
what is useful is brought here, a commit of someone else's with its author
named (`git cherry-pick -x` for a commit taken as it is; `Based-on:` and
`Original-author:` lines for one rewritten here; a line in the changelog), and
only after it has been read, gated and flown as any change is. A report of the
code flown on a real vehicle is recorded here and may be cited.

## 2026-12-23 (vla_d read through; a licence asked for)

Not a review of the forks: `cyan-ide7/vla_d` at `5689e3b` read file by file at the owner's word (its README and
`RUN.md`, the four patches under `drone_nav/`, the specification rows `vertical_safety.patch` adds, its audit
`documents/reference/DEPLOYMENT_AND_OPEN_SOURCE_AUDIT.md`), against this repository's `main` and their base
`00e837d7` (2026-10-05). The work is careful, done by this repository's own conventions (rows of the
specification with their change log, numbered runs, tests: of the patch's 9850 added lines about 4800 are
tests), and it is the first sign that the documents can be worked by.

- **The licence asked for.** The repository has no licence file, and its own audit says "ask the maintainers to
  choose a license before adding one". The owner asked on 2026-12-23, their
  [issue 1](https://github.com/cyan-ide7/vla_d/issues/1): a licence on the repository (MIT would match this
  one), or the parts they would share sent here as a pull request. Until an answer nothing of it is taken; an
  idea of theirs is written here anew and measured here.
- **Answered here since their base, by other means.** The overrun of a descending route's end (their K26; here
  K68, K69 and K78). A hold sent at speed (their K34: 25 of 27 holds at speed asked the autopilot for more than
  5 m/s^2, because the hold sent the position where the lease lapsed with a zero velocity): on their base
  `buildBrakingHoldTrajectorySetpoint` sent that position; today it sends no horizontal position, the measured
  velocity brought to zero and the braking's acceleration, the same cure. Their start gate
  (`mission_start_gate.patch`: the offboard node disarms until a start signal) has no place here: the stack
  never arms and never disarms (K29). The thrust shared by both axes (their K30) is counted here in the open
  sky's planning (V3: the vehicle hovers on 0.79 of its thrust), not as a bound in the offboard while a descent
  is arrested.
- **The lidar's clouds lost on the way, measured here: none.** Their K32: a best-effort reader received 57.5
  percent of the scans at keep-last 1 and 57.3 at keep-last 3 (77.1 over UDP alone), a reliable one all of them
  at 24 ms at the 95th percentile, so their memory and odometry had worked on 5.7 scans a second of 10. Their
  host is Docker Desktop on WSL2 on a laptop. Here the memory and the odometry read the clouds best effort too
  (`SensorDataQoS`, keep-last 1 and 3). By the odometry's own counter (`scans=` in its
  `LIDAR_INERTIAL_ODOMETRY` line, the last line's less the first's, over the time between them) it received
  9.96 to 10.03 scans a second of the 10 published in the five lidar flights of Urban on `301713a3` (r5747 to
  r5751: 1740 to 2132 scans, 0 to 13 let go by the odometry's own rule) and 9.98 in an inspection of 1703 s
  (r5735: 16995 scans); at a real-time factor of 0.35 the finals world's flights read 3.46 to 3.47 a wall
  second, 10.0 a simulated one (r5731: 7521 scans over 752 s of simulation). Nothing is lost on this host and nothing
  is changed; the memory has no counter of its own, so its share is taken from the odometry's, which reads the
  same topic. A host that loses clouds would show in that counter first.
- **Not here, and worth a measurement before anything is built.** The first two were taken as the design of
  roadmap item 47's following on the owner's word of 2026-12-23, written anew there; the third is left to
  item 63's world.
  - *A continuous objective* (their K31): `continuous_tracking` with the publisher's `target_id` in the
    navigation objective, a route that ends in continuation and not in a stop, the objective turned into a
    stop at its last sample when no sample came for 1.0 s (three times the publisher's measured interval at
    the 99th percentile at least, `objective_expired` in the health), and the target's position and velocity
    carried along, for a stop at the target's speed and a standoff from its predicted path. It is the
    interface roadmap item 47's following needs of the planner
    ([related_work.md](related_work.md), "How Products Follow A Moving Object", proposal 7).
  - *The following's acceptance course* (`make_e7_world.py`, `make_crowd_world.py`): a car that accelerates
    over 15 m, turns on a 25 m arc, runs 25 m, stands 8 s, starts again, turns on a 15 m arc and runs 95 m at
    2.5 m/s; the crowd variant adds cars of the same colour and people on foot. Their relay's rules over it: 5
    m behind and 3 m up, a step aside when the car drives at the vehicle, a re-acquisition by prediction, and
    "the car moves" decided with a hysteresis, since the tracker gave a standing car up to 4 m/s at the 95th
    percentile. Fuel's "Hatchback red" and "Walking person" (Open Robotics) are free to take from Fuel
    itself; their repainted copies and world generators are not.
  - *A floor above the terrain and a centering that knows the ground* (their K27 and K28), for low flight over
    open ground: 2.25 m kept above the 25th percentile of the last scan's returns within 2.5 m; a vertex whose
    clearance is set by evidence below it keeps its height and slides horizontally only. Before it their
    routes to goals 3 m up humped in 18 percent of cases and descended at the end in 31; after it none of 321.
    The centering here slides a vertex toward the clearance's maximum as it did on their base
    ([replanning.md](replanning.md)), so over open ground the same lift is likely; their words that the memory
    "rejects the returns on its ground plane and holds no open ground" were not found as a filter in today's
    memory node and are not measured. Both are for the open sky's world of roadmap item 63, where a low
    mission over flat ground would first be flown.
  - *A route that runs back behind the vehicle* (their K33): the departure's preferred anchor gives way when
    it lies behind the start, and a path that runs back past a bound is replaced by the straight connector
    where that validates. No such rule stands here; whether the routes here run back is not measured.
  - *The setpoint's source in the log* (their K35): one line at every change of what the outgoing setpoint
    comes from (the horizon, a hold, a braking, the takeoff). Nothing here says it in one place.
- **Windows.** On Docker Desktop with the host's network the XRCE agent's answer over the loopback goes to the
  container's gateway and not to the PX4 client's socket; their `xrce_container_ip.patch` points the client
  at the container's `eth0` address (`PX4_PARAM_UXRCE_DDS_AG_IP`). Nothing here names Windows, WSL or Docker
  Desktop; it is the first known trap for a user who comes from there.
- **Their own trouble is the host.** A vision-language model beside Gazebo and the stack takes the simulation
  under their watchdog's 0.30 of real time ("reached takeoff but stopped when RTF dropped to 0.29"). A world
  slowed on purpose (`REAL_TIME_FACTOR`; K24, K25) flies every period of the stack on the simulation's clock
  and needs no watchdog's stop.

## 2026-12-19 (the third review; 35 forks, 188 stars)

The window 2026-11-22 to 2026-12-19, read through GitHub's API (the forks' list and each fork's commits over
`main`, the code search for the repository's name outside it, `tools/github_traffic.sh`).

- **The forks:** 35, two of them new (`Yustnust`, 2026-12-16; `vankamaravind5-lang`, 2026-12-18). Thirty-four hold
  no commit of their own; `hundong2/px4-ros2-drone-nav` holds its one of 2026-09-20 (the guide's idea, taken on
  2026-11-26). `naipi11/PX4-ROS2-NAV` (the copy) stands at `9bde562b` of 2026-11-16, as at the last review;
  `naipi11/px4-ros2-drone-nav` was last pushed on 2026-11-12. `Lotus56/the_interceptor_drone` is now
  `Lotus56/S.A.M_Interception_Drone_Technical` (pushed 2026-11-22): the interception of aircraft, which this
  project removed.
- **A project that flies on this stack: `cyan-ide7/vla_d`** (published 2026-12-14; commits of 2026-12-04 by
  `Theclasspro1`; no licence file, so nothing of it can be taken). "Follow a car with a drone by a spoken-style
  command", in simulation: a detector (YOLO-World tuned on VisDrone) and a vision-language model (Florence-2-base)
  find the car in the vehicle's camera, a tracker keeps its place, and a relay sends follow goals to this stack's
  planner. The drone's side is `formiat/px4-ros2-drone-nav` at `00e837d7` (2026-10-05) under four patches of
  theirs, the largest `drone_nav/vertical_safety.patch` (102 files, 11 860 lines). What that patch adds, by the
  specification rows it carries: a navigation objective that is continuous (`continuous_tracking` with a target's
  id: the goal is a sample of a moving target's follow point and the route to it ends in continuation, with no
  terminal stop); a limit on the vertical speed toward the lowest height of the route ahead ("descending route
  ends overrun by 0.9 to 1.9 m in the VLA test world", seven flights after it within 0.18 m); a floor above the
  terrain a mission may set; a centering that does not lift a vertex over open ground; a bound on a route that
  runs back behind the vehicle; a hold sent at speed as a velocity brought to zero; the lidar's clouds read
  reliably. Their own words on the state: "the latest short live test reached takeoff but stopped when RTF
  dropped to 0.29 ... mission completion is not yet verified". What it means here: (1) it is the first use of
  the stack as a component of someone else's system that this review has found; (2) it is the following of a
  target the operator names (roadmap item 47), built outside, with a network as the detector (item 50); (3) the
  overrun of a descending route's end that their patch answers was answered here since their base by K68, K69
  and K78 (the stopping laws along the motion and through the swept column, the descent bounded by where it
  stops), by different means; whether their cases pass on today's code is not measured. Asking the authors for
  a licence or for their flights' records is the owner's.
- **Mentions** (the code search, repositories other than forks): `DroneWuKong/drone-integration-handbook` (30
  stars) lists the repository in its watch of emerging technology at v0.9.0, "watch-only; capability
  unverified"; `Kmedrano101/px4_drone_dev` names it as "the one natively Jazzy + PX4 1.17 stack found" among
  planners with obstacle avoidance (by the Discourse post of v0.2.1); `Taz33m/FlyFireFighter` cites the smoke
  model's range attenuation as "a stronger sensor-simulation reference than visual fog alone" and notes that
  the thermal image is left untouched by smoke; `desboisGIT/Maverick` and `Bikash-Prem/AVIA` list it as a
  simulation reference; `protkjj/drobot-research` read the README for the SubT Urban world under Harmonic;
  `Ishan01official/AER` summarised the release v0.6.0; `SohamWalam11/RosFix` (a static analyser of ROS 2 code)
  has it among its candidates; `hundong2/laboratory` links its Korean guide. `PKU-YuanGroup/OpenMHS` is the card
  of 2026-12-18 above.
- **Traffic** (14 days to 2026-12-19): 555 views by 248 visitors, 1607 clones by 451, as on 2026-12-18.
- **No report of the code flown on a real vehicle.**

## 2026-12-18 (a catalogue's card, and where the visitors come from)

Not a review of the forks: two things read that day.

- **OpenMHS** (`PKU-YuanGroup/OpenMHS`, MIT; a registry of hardware and
  simulators for agents) carries a card of this repository, pinned to
  `2f2e220` of 2026-10-10: skipped as "not a device", which is right, with
  the reason "the scan finds no device or simulation evidence" and
  `simulation: false`, which is not (its own scan counts 11 Gazebo and 29
  ROS 2 markers). The owner asked for the card to read as a simulation
  environment: their issue 86.
- **The visitors** (`tools/github_traffic.sh`, the 14 days to 2026-12-18):
  555 views by 248 visitors and 1607 clones by 451. By referrer, visitors:
  GitHub itself 30, Google 14, LinkedIn 10, chatgpt.com 9, Bing 4, Zhihu 3,
  YouTube 2, the ROS Discourse post 2, airobotnews.com 1, Baidu 1. Of the
  248, 219 opened the front page and 8 the package's directory: the README
  is what nearly every visitor reads and all that most read, and it was cut
  that day from 852 lines to 220 (roadmap item 62). An assistant's answer
  sends as many people as LinkedIn does.

## 2026-11-22 (whose vehicle could fly it)

A flight of this code on someone else's vehicle was weighed in the owner's
discussion of that day; no fork shows a vehicle that could make one.

- **naipi11:** none in sight. Their own words (`d59ba2ac`, 2026-11-14): "a
  target vehicle's braking distance and its camera's confident range stay
  unestablished until one is flown". Between our `4fc128d9` and their head
  `9bde562b` the copy gains no recording from sensors of its own, no
  calibration and no parameters of an airframe (read here by the names of
  the changed files). Whether a vehicle exists is a question to ask, and
  asking it is the owner's.
- **Lotus56:** a printed airframe (print files and photos); its README names
  no electronics and says "our plan, not yet working code"; unchanged since
  2026-10-26. A weak candidate, and by its subject not one to join: the
  interception of aircraft, which this project removed (the Completed items
  1 to 5).

## 2026-11-20 (the second review; 33 forks listed)

The window 2026-11-12 to 2026-11-20. `naipi11/PX4-ROS2-NAV` has no commit
after 2026-11-16 (its head `9bde562b`); every other fork holds no commit of
its own that is not here; one new fork, `kaveh-hooshmandi/px4-ros2-drone-nav`
(2026-11-14), a copy; `Lotus56/the_interceptor_drone` is no longer listed as
a fork and is unchanged since 2026-10-26. No sign of a real vehicle. What of
naipi11's work, read for the first review, is not here and applies (the
agent's reading, taken by the owner's word of 2026-11-21; their code read by
its diffs, not built here; roadmap item 43 points 5 to 7):

- **The cleanup tells checkouts apart by the image or the mount** (theirs:
  `20121042`, by the mount alone). Here
  `scripts/cleanup_sim_processes.sh`, `container_belongs_to_repository`,
  still takes a container for this repository's when it runs the dev image
  *or* mounts the repository: a second checkout on the host runs the same
  image, and one checkout's `stop_sim.sh` between its flights stops the
  other's flight, which then reads as the host's or the autopilot's failure.
  A base was flown here in a copy beside the working tree on 2026-11-19 and
  20 (`072941ab`), one flight at a time; nothing was stopped, by the order
  alone. To take: the mount alone.
  **Taken on 2026-11-22** (144622d8, their name in the commit and the
  changelog), with a half this review had not read: the process half of
  the cleanup bounded to its own pid namespace (theirs: `bb3e6d20`; on the
  host `ps` lists every container's processes, and the cleanup selected
  them by their command lines). Both rewritten here: the root's mount
  alone, where theirs takes any path under it; the filter where the live
  process table is read, where theirs passes a test's argument through the
  selection.
- **One flight a checkout** (theirs: `54635cd6`, `cc30b16a`: a lock
  directory with its owner's pid in `run_drone_nav_sim.sh`; a second flight
  refused with the owner named, a dead owner's lock taken over). Here there
  is no lock: a series started twice overwrites a run's record under one
  number, and two flights of one checkout share the models' directory, the
  world and PX4. To take.
  **Taken on 2026-11-22** (480c9b57, d7c7a30d; their name in the commit and
  the changelog): the rule, not the code. A pid written by one flight means
  nothing to the next here (a container and a pid namespace a flight), and
  the first flight is stopped by the second launcher's cleanup on the host,
  before the flight script; the lock is `flock` on a file the host and the
  containers share, taken by the launcher before its cleanup
  (`scripts/flight_lock_runtime.sh`). Their move of the lock to a file of
  its own (`cc30b16a`) was not needed.
- **The clause of a refused latest-evidence revalidation** (theirs:
  `b7b2a6d2`, with the path's points built once in `d7ed1713` and the unused
  boolean removed in `9bde562b`). Here `revalidateFiniteExecution`
  (`execution_supervisor_3d_horizon.cpp`) returns a boolean: inside
  `evidence_not_current` an obstacle that stands on the path is not told
  from a revalidation that could not be made (a view incomplete, no raw
  world). The other half of what was taken on 2026-11-18 for the control's
  evidence. To take, with the points built once from the start.
  Taken on 2026-11-24 (roadmap item 43 point 5), rewritten on this tree: one
  function answers with the clause, the path's points built once in it, no
  boolean beside it; the clauses and the two kinds of an occupied path, the
  function `evidenceRevalidationFailure3D` and the test
  `TheEvidenceRevalidationNamesTheViewItRefused` are theirs. Differently
  from theirs the view is named apart from the clause (`command`,
  `braking_fallback`, `stop`, `hold`), a hold whose position meets evidence
  says `hold_position_meets_raw_evidence`, and the commit's line is printed
  for every such refusal, not once a second.
- **The guard of PX4 SITL's MAVLink ports: not taken.** A foreign pymavlink
  client took their port 14550 and spoiled four flights (their host carries
  another simulator). This host flies one simulator and no other MAVLink
  client; the foreign load that voided flights here (an Android emulator)
  was processor time, not datagrams. To be weighed again when a second
  MAVLink client or simulator stands on the host; the lock above answers
  the case of two flights of one checkout.

## 2026-11-17 (the first review; 34 forks, 174 stars)

| Fork or copy | Its own work | What is in it |
|---|---|---|
| `naipi11/PX4-ROS2-NAV` (a copy, not a fork; MIT; from our `4fc128d9`) | 34 commits, 2026-11-12 to 2026-11-16 | see below |
| `naipi11/px4-ros2-drone-nav` | the branch `archive/incoming-fixes-20261108`, 33 commits over v0.5.0; the pull request #2 (closed by its author on 2026-11-12: "moving this work to our own repository") | see below |
| `hundong2/px4-ros2-drone-nav` | 1 commit (2026-09-20) | a Korean README, a course of six chapters, an HTML map of the architecture with links to the code; the state of 2026-09-17 |
| `Lotus56/the_interceptor_drone` | 5 commits (2026-10) | an interceptor drone's plan and a printed frame; this project kept whole under `legacy/`; no code of its own |
| the other forks | none | copies |

### naipi11

An engineer working with an agent by this repository's own rules (a changelog,
a register of debt, run numbers as evidence). What the copy holds since
2026-11-12, by its commit messages (not yet verified here):

- **A stop refused by its own commit evidence** (their run
  `20261113T091953Z-1573`): the vehicle flew its last 2.8 s at 1.8 m/s into a
  wall after seven stop attempts were refused at publication and twenty-four
  horizon commits were refused (`evidence_not_current`,
  `control_evidence_not_current`) with the feedback 20 ms old. Their work in
  `execution_supervisor_3d_horizon.cpp` and the publication of stops, with
  tests, and the tools `crash_window.py`, `stop_supersession.py`,
  `stop_without_successor.py`. Their measurement over 88 flights: 1681 of 1691
  stops replaced within a second, 113 ms at the median. **To verify here first**
  (roadmap item 43).
  Read again on 2026-11-17, their history whole: the crash's verdict was
  withdrawn by its authors the same day (`16b16932`: the autopilot had exited
  4 s before the contact, the status read was a stopped stream's last value;
  the first review here missed that commit). What they kept is the measure and
  a question: the refusal that precedes a stop named by its clause
  (`b7b2a6d2`: in one flight all 16 were occupied evidence, the world's
  answer), a stop costing about 0.1 m of a 0.4 m braking distance when a
  reroute follows and carrying the vehicle when none does (`9fbd7ee7`,
  `stop_without_successor.py`), and whether a stop should latch until the
  vehicle is at rest. Here the same lines read over the 1099 flights kept on
  2026-11-17 (`tools/flight_sweep.py`): 14 024 stops published, 7850 refused
  lines (one a second at most, 3024 of them refused at the commit), 221
  flights with five or more in a row and 45 in the longest (r3400, a flight
  voided for the host's load), 8133 revocations of a moving vehicle, the
  fastest at 15.1 m/s on the open sky: a refused stop here hands a moving
  vehicle to the offboard's blind brake.
  Done here on 2026-11-18 and 2026-11-19 (roadmap item 43 point 1,
  specification K86). Taken from them, with their name in the commit
  (`d1ad24fe`: `Based-on: naipi11/PX4-ROS2-NAV c2fed51a`, `Original-author:
  naipi11`) and in the CHANGELOG: the idea of naming the clause that leaves a
  commit's control evidence not current, and the clause names; their code was
  read (`b8592414`, `c2fed51a`, `b7b2a6d2`) and none of it copied. Not taken:
  their tools (ours, `tools/refused_stops.py`, reads what followed each
  refusal by the truth) and a stop latched until rest (a prohibition by
  history, I3). Measured here over the 1099 flights (`tools/refused_stops.py`):
  7599 revocations of a moving vehicle in the counted flights, 2673 of them
  with a certified stop refused only at its commit, 132 of those within 0.5 m
  of a surface against 5.7 to 16 percent of an Urban flight's airborne time
  spent that near anyway; their reading "a stop is the world's answer" holds
  for the stops refused in preparation and not for those 2673. The rule: such
  a stop is prepared once more from the newest input and committed through
  the same checks.
- **PX4 SITL stopping in flight** read from the ulogs (every topic ends at one
  stamp while the truth goes on): `scripts/px4_liveness_runtime.sh` records the
  autopilot's exit; a flight so ended is the host's, not the stack's.
  Taken on 2026-11-24 (specification A15, roadmap item 43 point 2): the
  autopilot's own process found under its job and judged alive by its state
  in `/proc` (`b2962c21`), read when the launch has returned; such a flight
  is void in the manifest, the mission check and the host's verdict. The
  exit status of `c2af6500`, which launches the autopilot through a FIFO to
  have it, is not taken.
- A guard of PX4 SITL's MAVLink ports against foreign command frames, the
  process cleanup bounded to its own pid namespace, one flight per checkout.
- `tools/airframe_braking.py`: the airframe's braking from the true pose.
  Taken on 2026-11-24 with their name in the file (`d59ba2ac`), runs named
  as here and the plausible entry speed the open sky's.
- **A lattice edge left blocked by the probe budget** (`a690f87d`, `0564011b`,
  `a4a35bff`, 2026-11-06 to 08): a blocked edge whose waypoint fan stopped on
  the update's budget was cached as a refused one and never retried on a
  world that stands still (their frozen map of r3510: no route in 300
  updates at 256 probes, a route at a million). Their repair: the fan keeps
  a cursor in a bounded queue, with an overflow bitmap and a change epoch,
  served before the repair with an even share an edge.
  Taken on 2026-11-29 (roadmap item 43 point 3, specification K96) with their
  name in the commit (`86022646`: `Based-on: naipi11/PX4-ROS2-NAV a690f87d`
  and `0564011b`, `Original-author: naipi11`) and in the CHANGELOG: the
  finding, the idea of carrying an unfinished fan to later updates, the hand
  of an opened edge to the D* session with both its ends, and two tests,
  rewritten on this tree. Their code was read and not copied: measured here,
  the budget ends in nine updates of ten and six hundred edges an update are
  left, which a queue at the budget's rate cannot drain, so the budget was
  first taken off the edges no detour can open and the rest is served where
  the searches ask again. Since 2026-12-01 only for a vehicle without a route
  to its goal: given to every blocked edge at all times, the detours took the
  lidar set's routes off the lattice's levels, and two flights in the finals
  world met a ramp so (specification K96's change log).
- The pull request #2: the log line of a refused stop carries the evidence it
  was derived from (70 lines, three files).
- Taken on 2026-11-18: the clauses of the previous control's evidence
  (`c2fed51a`), rewritten on this tree and named in the log of a stop refused
  at its commit; their wider log line of `b8592414` covers the stop's
  preparation, not its commit, and was not taken.
  Taken on 2026-11-24 (roadmap item 43 point 5): a stop refused in its
  preparation prints the identities of everything it was prepared from, in
  their fields and their order. `crash_window.py` is not taken as a file (it
  reads the stack's bag, which a flight here records only on request): its
  table of what was commanded against what was flown, with the autopilot's
  mode, is printed by `tools/crash_context.py` from the records every
  headless flight keeps. `stop_supersession.py` is covered by
  `tools/refused_stops.py`.

From the earlier branch over v0.5.0 (ideas and tests; the code no longer
applies): the lattice edge the probe budget did not reach is cached as blocked
until an obstacle is removed and their resumable refinement of such edges
(taken on 2026-11-29, above); the lidar's self filter of 0.9 m drops true
returns of walls between 0.4 and 0.9 m while the propellers end at 0.386 m
(`c45777e1`: the radius lowered to 0.40 m from one recorded scan, 5887 close
returns all within 0.40 m and 16 wall returns at 0.887 to 0.899 m lost to
0.9). Verified on 2026-11-30 (roadmap item 43 point 4, specification K97)
and not taken: the measurement holds here on both sensor sets
(`tools/self_returns.py`: the lidar's own returns end at 0.394 m, the camera
set has none, and the cylinder takes the world's returns beyond them), and
the cylinder lowered to it was flown twice and withdrawn, the 0.9 m being
the planner's model of the body and not the propellers' reach. Their
question is named in the commits and the CHANGELOG. Stereo matching on
Middlebury and RGB-NIR pictures stays open (roadmap item 51).

### hundong2

The idea taken: a short guide in English and a map of the architecture with
links to the code (roadmap item 49). His text describes the state of
2026-09-17 and is not copied. Done on 2026-11-26: six steps under
[`docs/guide/`](guide/01_basics.md) and
[`docs/guide/architecture_map.md`](guide/architecture_map.md), written on
that day's code, each naming him as the idea's author.

### Lotus56

A sign of demand for target following (roadmap item 47) and a possible first
airframe. Interception of aircraft is a defence subject.
