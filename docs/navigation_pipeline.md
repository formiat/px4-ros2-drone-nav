# Navigation Pipeline

The production pipeline converts current vehicle state and obstacle evidence
into a timestamped local trajectory horizon.

## 1. Raw World Snapshot

The obstacle-memory node integrates accepted 3D lidar returns into sparse
observed `Occupancy3D`.
`/drone_city_nav/obstacle_memory_status` carries the producer and sequence
heartbeat without copying the grid. The 3D profile publishes a revisioned
`/drone_city_nav/raw_obstacle_snapshot_3d` base plus
`/drone_city_nav/raw_obstacle_delta_3d` dirty chunks. RViz and provenance
representations are debug-only and are never planner inputs. The memory's
moving layer (specification K65) holds what moves by how it behaves (never a
column that stands taller than a body: that is a surface), and the
bodies the memory follows (K66: read by the thermal core's marks, one body
a group of marks, laid by its apparent size where the range sensors return
nothing of it, kept where they stood while a look the vehicle can still
have at the place is outstanding) reach the planner as
`MovingBodyEvidence3D` with every scan, the place kept for each (reaching
the vehicle's way out while the body is within 10 m) and its sweep occupied
in the snapshots between scans. The planner turns the heading to the place
of a body the last scan did not show (K87: the gaze's rule `body`; a
stationary hold turns too), so that the look is had; with no such body it
turns the same way to the nearest cluster the scan saw stepping that the
memory does not read as a body and the thermal core's frame did not hold
(the message's `unread_places`), a body's first look or a wall's skin.

In no-static mode the reconstructed raw state is the planning world. The 3D
pipeline publishes the current physical scan first, integrates persistent memory
on a latest-value worker, and transports immutable world revisions at a bounded
rate. Base snapshots are adaptive and intervening updates are cumulative dirty
deltas, so skipped superseded messages do not invalidate the newest state. In
static mode the planner loads raw Occupancy3D directly and does not merge
the sensor grid into the static 3D map.

Sensor liveness, raw-map content, and local planning state have independent
identities. `LatestObservation` is refreshed by the lightweight heartbeat even
when the scene is unchanged. `RawMapVersion` changes only with reconstructed map
content. A `LocalWorldGeneration` binds one raw version, the pose used to select
the local window, the CPU ESDF, the active GPU ESDF revision, and compatible
topology evidence. A heartbeat never rewrites ESDF content timestamps or map
revisions.

## 2. ESDF Preparation

The production MPPI node prepares a mode-specific occupied-distance field
asynchronously. Static mode extracts a local dense distance window from the
precomputed chunked cache associated with raw Occupancy3D. Fingerprint or format
mismatch falls back to the exact runtime EDT. No-static mode reconstructs the
revisioned observed occupancy and builds a recentered local
`KnownObstacleDistance3D` window. Distances are defined in both free and unknown
voxels from confirmed occupied sources only; a missing or out-of-window value is
neutral.

The no-static cache stores immutable sparse 8-cubed source and distance chunks.
An exact occupied-source index covers the capped influence halo around the local
output window. A dirty update verifies occupied changes against the dirty-chunk
lineage, structurally shares unaffected chunks, and recomputes only output chunks
within the inserted or removed source's exact distance cap. Broad, reset,
incompatible, over-budget, or incomplete-lineage work falls back to a full sparse
cache rebuild, not the retired dense three-pass observed EDT. Free/unknown
relabeling still refreshes the local observed classification while reusing the
same distance cache and dense GPU buffer. Only the immutable controller upload
boundary materializes a dense float projection; no dense nearest-source array is
retained. MPPI continues
using the last complete immutable field until a newer coherent generation is
ready.

Coherent-world publication and route activation must serialize through explicit
world and execution authorities. A completed asynchronous ESDF build replaces
only immutable world resources and cannot copy, clear, or restore route state.
The resident world, planner transaction, materialized route, compilation
candidate, admission report, and pipeline telemetry are separate immutable or
value-stage artifacts. Their remaining migration into a sealed trajectory and
single execution manager is tracked by
[`navigation_architecture_remediation.md`](navigation_architecture_remediation.md).

Rate-limited work is retained by a latest-wins deferred scheduler. The newest
pending state is processed when the rate deadline arrives even if no later
sensor message appears. A pose-driven recenter request is urgent and may build a
new local generation before that deadline. Planning starts only when the
captured CPU generation names the ESDF revision active in the GPU engine.
Observed generations additionally carry a coverage certificate naming their
exact raw source, the occupied source fingerprint, maximum distance, and whether
the dense distance transform was rebuilt or reused.

Distance classifications are:

- raw collision: hard reject;
- critical band: highest non-collision risk;
- planning band: elevated risk;
- preferred space: normal risk.

The current defaults are defined in `config/urban_mvp.yaml`; documentation must
not duplicate YAML as a second parameter source of truth.

## 3. Persistent Full-3D Route Planning

Production point-to-point navigation has one strategic route producer:
`PersistentDStarLitePlanner3D`. Static and no-static profiles both search a sparse
`(x, y, z)` motion graph. Its level-zero graph is a complete minimum-resolution
26-connected lattice. World-aligned power-of-two overlays add 26-connected long
edges at higher levels; lazy swept-footprint validation accepts them in open
volume and the unchanged level-zero graph supplies local resolution around
obstacles. The authoritative raw occupied set and the physical
swept footprint are the only hard collision constraints; unknown space remains
traversable and has neither a penalty nor an eligibility gate.

Launch support is separate, anchored contact evidence: the pose the vehicle
rested at before takeoff, whose occupied cells its body overlapped there. It is
anchored only while the land detector reports contact and the vehicle is at
rest, so a navigation stack that starts after takeoff anchors none rather than
exempting evidence the body never rested on. It is released once the body is
clear without it and the vehicle has left its envelope in any direction, a
departure sideways included. Its anchor seed is its own: a world derivation
never requires the vehicle's current pose to match it, or an unreleased support
would reject every observed world once the vehicle moved and leave the stack
without evidence at all.

The vehicle's own pose is proprioceptive contact evidence. The footprint has
two radii: the validation envelope (`physical_footprint_radius_m`, the body
plus the clearance every motion keeps) and the physical body itself
(`physical_footprint_body_radius_m`, rotor tips included), and the hull's own
axial extents stay on the body (`body_lower_extent_m`, `body_upper_extent_m`)
while the envelope's may carry clearance beyond them. Every validator stands
that hull upright, planner and execution alike: the planner's lattice, the
route compiler, the certification and the executed-horizon validators all
judge the same body, so a route the planner admits is one the executor can
fly and the planner can depart from wherever the executor brought the
vehicle. The tilt the airframe reaches is the tube's business, the lean law
(`TrackingErrorTubeConfig3D::maximum_body_tilt_rad`, `maximumBodyTiltRad`:
the thrust axis at the horizontal and vertical acceleration limits together,
`tiltEnvelopedFootprint`): the tube measures its clearance from the hull
enveloped over every tilt the dynamics reach, so where the leaning hull no
longer fits the speed falls to the progress floor and the airframe is asked
for no more than gentle motion. Tilting the whole body per command in the
execution validators while the planner validated the upright hull laid routes
a quarter of a metre above roofs where every accelerating horizon and every
stop was rejected, and one recorded flight rested beside such a roof for a
quarter of its mission; making the taller leaned body the hard rule of every
validator instead turned every covered street into a trap once mapped, and
two recorded flights rested under an awning for two hundred seconds each.

A vehicle leaves a tight spot the way it entered it, at hover, so a departure
is the hull's business too: the legs leaving the vehicle, the departure
waypoints and every step of the escape fill are validated with the departure
body (`PersistentPlannerConfig3D::departure_footprint`, the hull unless
configured otherwise). The route records the station its departure ends at
(`CompiledTrajectory3D::departure_end_station_m`), and every validator that
holds the route, the route compiler, the certification, the executed-horizon
validators and the continuation checks, gives its proprioceptive seed that
departure as a chain (`ProprioceptiveFreeSpaceSeed3D::departure_chain`,
`departureChain3D`): the contact volume is swept along it, so evidence the
envelope cannot clear while the vehicle threads its way out is contact for the
whole departure and an obstacle nowhere else, and the physical body stays a
hard rule at every pose of it. An escape whose exit the search then exhausts
as well is retired and the fill resumes for another exit. Occupied evidence
that overlaps the envelope at the proprioceptive seed (the current pose,
widened by half an observed voxel) is contact rather than an obstacle: the
vehicle demonstrably stands there. Every raw validator (planner departure,
route candidates, certification, the finite execution path, hold validation)
exempts exactly that evidence from the envelope, for every candidate pose of
that validation, with no condition whatsoever on where the body then moves. A
rule of the form "no closer than it already is", "only away from the surface",
or "not along the wall" is a prohibition on moving through free space and is
forbidden here: free space stays traversable in every layer. What the
exemption never removes is the body: evidence in the margin between the body
and the envelope at the seed stays binding for the body, so a candidate pose
whose physical body reaches it is a collision like any other, while evidence
the body itself overlaps at the seed is contact through and through, allowed
exactly as far in as the vehicle already is: an occupied voxel says nothing
about where inside it the surface lies, so pressing deeper into it is not
moving through free space, while holding, departing and every free direction
stay open. Evidence
the envelope does not touch at the seed binds exactly as it always does. The
half-voxel tolerance widens what counts as contact and nothing else. The seed is transient evidence
like the newest lidar returns: each validation builds it from the pose its own
execution input reports, never from the pose a resident route was certified
from. A seed frozen into a certified world would stop exempting evidence that
closed in on the vehicle since, and a moving vehicle would lose every validated
motion, including the braking tail that stops it. Departing from a wall that closed
in on the body therefore validates; any further approach is a collision, and
evidence the body does not overlap at the seed (the rest of that wall, any
other obstacle) is never exempt. The resident search graph never sees the
seed, so pose refreshes do not invalidate cached edges or D* labels.

The planner retains its D* Lite state across compatible world revisions. Occupied
voxel deltas update only affected vertices, while unchanged raw occupancy reuses
the existing search state. An occupied delta invalidates only incident cached
edges and already resident D* states inside the maximum-edge sweep reach. Search
that reaches its per-tick budget remains running and resumes through the typed
planner-session queue independently from whether the same update produced a
publishable complete incumbent. An incomplete prefix is not published as a
substitute mission route.

Every edge uses the shared `FlightTimeModel3D`, so horizontal and vertical speed,
acceleration, jerk, and stationary turn limits contribute to one time objective.
The materialized result is then geometry-optimized, assigned a speed-dependent
tracking tube, compiled into immutable execution geometry, and certified against
the exact raw world lineage before activation.

`RouteExecutionManager3D` retains the accepted mission intent and route identity
across ordinary world updates and owns the pending successor and resident plan
under one lock. Successor search starts from a
certified future station and must preserve stopping distance, measured p99
planning latency, and overlap reserve. A newer occupied observation repairs only
the affected suffix or hands the vehicle to a certified stop; it never clears a
still-valid prefix.

Offline `FreeSpaceTopology3D` remains optional static evidence for passage
identities and constrained spans. It is not an online route producer, does not
arbitrate against the persistent planner, and cannot make unknown space hard or
costly. The retired 2D/3D risk lattices, online incremental topology/frontier
planner, strategic lattice adapter, and plan-level route arbitration are not part
of the production graph.

Route activation is then a single optimistic transaction over that immutable
resident world plus the jointly captured pose and
`CommittedExecutionAuthority3D`. The
current-pose connector and remaining suffix are swept against the raw occupancy
from the same producer lineage at or beyond the resident ESDF source revision;
this lets final validation consume newer obstacle evidence without mixing the
resident CPU ESDF, GPU ESDF, and topology generation used for planning.
Collisions in an already passed prefix do not reject the route. The same pose
and applied control drive the dynamic handoff simulation. Publication is
abandoned if the resident world, objective, or captured raw snapshot changes
before the execution manager commits it. Unknown voxels remain traversable
during this raw check.

The acceleration a horizon point carries is the acceleration of the trajectory
the offboard is asked to fly, which it feeds forward to the vehicle: the
command where the integrator let it through, and the command plus the clamp's
share where a speed cap shed the excess the command would have added, so the
vehicle never accelerates past a cap the model believes it is braking under.

The offboard's applied-control feedback names the horizon it executes. The
owner installs it as the applied control when it names the owner's horizon
or, in planned mode, the immediate predecessor: the owner republishes its
horizon every control interval, so the feedback of the previous publication
is the control being applied now. The admission, the authority's
applied-control contract and the freshness rule of the execution input all
apply that one predecessor rule, and a new lease inherits the witnessed
control of its predecessor horizon instead of starting unwitnessed until the
next feedback lands. Feedback of an older or unknown horizon
revokes the latch, and the planner then falls back to the measured
acceleration for control continuity; that fallback anchors the jerk limit on
the vehicle's response rather than on the command, so it is meant for gaps,
not for steady operation.

The production execution boundary has one authority owner. The manager
atomically replaces a captured pending successor and resident authority; a
successor that loses an optimistic race leaves both unchanged and requests a
fresh read. Plan, horizon owner, pointer-identical versioned input, and matching
applied-control evidence are read through one immutable atomic pointer. Every
feedback, lease, revocation, and transition update validates the exact captured
authority before publishing a complete successor revision.

Initial search heading uses a cascade:

1. velocity heading at normal speed;
2. previous accepted-route tangent at low speed;
3. mission direction when no accepted route exists.

### The Open Sky's Leg

Where the planner is given a margin to fly over what it has seen
(`persistent_planner_overflight_margin_m`, 5 m wherever the lidar navigates;
specification K76) and the memory has looked up from the route's start and
seen the way to the leg's level free (under a roof it is occupied or
unseen, and the searches plan as in any cave), it offers, before any
search, the leg over everything the memory holds: the level is the top of the highest obstacle
within the clearance reach of the leg's ground track plus the margin; the
climb is the one of two to one, one to one and straight up that the body's
sweep clears and the clearance-ranked time model flies soonest; the descent
is as long as the leg's speed over the vehicle's speed of descent asks, its
first 12 m at half that slant, to a foot a metre and a half over the goal
5 m short of it. Unknown space on the leg is free (I1). The held leg is
taken again from where the vehicle is at every update, so what is seen
since raises it; the consumer is handed the risen leg when its own route
is released, and a route the clearance law holds under half the cruise in
level flight is released for it (`CONSTRAINED_LEG_RELEASE`). While the leg
is held the lattice searches idle.

## 4. Target And Speed Policy

The planner selects a lookahead point on the active persistent route. World
profile selects distance-evidence preparation and observation limits, while
cruise speed, absolute speed, and acceleration are explicit map-independent
parameters.

On the default stereo profile the sensor-braking bound is directional: 5.2 m
of range inside the pair's field (specification K7), 2.8 m inside a time-of-flight cone, and for
a motion the vehicle does not face, the range memory has observed along it
(nothing, where that is no more than the physical margin, until the gaze has
turned the vehicle). [`trajectory_optimization.md`](trajectory_optimization.md)
has the law.

Reference speed is bounded by:

- mode cruise and absolute limits;
- curvature preview;
- sensor-observation range and physical stopping capability;
- the bodies the memory follows (specification K66): the speed the vehicle
  can stop from before a body's envelope the commanded motion closes on,
  less what the body closes meanwhile, and before the worst place a body
  within its walk of the vehicle may stand in; a climb and a route that
  leads away from the body owe it nothing;
- goal approach;
- the finite certified route endpoint and the reserve needed to stop before it;
  both, where the vehicle is to stop, no faster than the distance left over
  e times the lag the laws charge (specification K134: a loop that follows
  with a lag passes a stop it is driven to any faster);
- the first route sample the persistent raw world blocks, braked toward as
  toward a route end while the replacement is searched;
- the first route sample the latest sensor scan touches within the distance the
  vehicle needs to react at its absolute speed limit (the sensor braking
  contract's required detection range), braked toward in the same way. The
  persistent memory integrates a hit only after its own confidence stages;
  until then the route is clear to everything but the horizon's own
  validation, which meets the hit at the end of the horizon and stops the
  vehicle hard. The scan bounds the route ahead as it bounds the horizon; the
  persistent memory stays the authority on the route itself, so a single scan
  slows the vehicle and never releases the route;
- constrained-route span limits.

When no executable route exists in either mode, direct flight to the distant
mission goal is forbidden. The planner publishes a typed stationary hold while
route search continues.

Route availability and local-horizon executability are separate contracts. If
the active route exists but MPPI produces no
physically executable next horizon, the planner first validates the unchanged
remaining trajectory of the previously published finite path against the
current raw world. If that trajectory became invalid, the planner may rebuild
the remaining control intent from the measured state, embed endpoint
deceleration inside the remaining control slots, and validate the complete
rebuilt path. Either continuation retains the previous validity deadline and
ends at rest. Only when neither path is executable does the planner publish a
`no_executable_horizon` position hold. A newly validated finite path supersedes
that hold immediately;
recovery does not wait for the vehicle to become stationary. Loss of the
persistent route first preserves any still-executable finite path, and clearance tiers do
not trigger this hold.

### The Open Sky's Speed Laws

The open sky flies the same laws, and since roadmap item 45 the same
profile (specification V3: cruise and limit 15 m/s, 5 m/s^2 in the plane,
read from the airframe's measured envelope). What tells it from a cave is
measured: the lidar's scan reads whether the sky is open over the vehicle
(K88), and on a tick whose frame saw it open the braking contract's range
is the lidar's whole 35 m for obstacles of 0.75 m (K75), 14 m and the
voxel under a roof. Three readings matter under the open sky. The unobserved
frontier's law counts as observed what the latest scan's cone of clear sight
along the motion reaches (K85), on the route's measure and the executed
horizon's alike: the memory integrates a scan later than the vehicle at
14 m/s needs it. On a descent the route end's law takes the least of three
(K78): the distance to the end at the whole deceleration, the same at 0.6 of
it (the thrust is one, and the descent's arrest takes its share), and the
speed at which the descent comes to nought at the route's lowest height
still to fly, at 0.8 of the vertical guarantee with the loop's lag. And a
goal another leg follows captures a vehicle that passed it where it rests
inside the capture radius, while the mission's last goal, which is landed
on, keeps the rest within 0.75 m (K79).

## 5. Constrained Route Spans

Static air passages are ordinary physical free space. The separately loaded
`FreeSpaceTopology3D` index provides optional passage identities, volumes, and
cooperative conflict evidence after the persistent planner produces raw-safe
route geometry. It does not add strategic successors or compete with D* Lite.
Intersection of the certified route with derived passage volume creates a typed
constrained station interval; local clearance analysis remains validation rather
than a nearest-opening selector or separate route lifecycle.

## 6. GPU MPPI

Each planning tick:

1. shifts the previous nominal controls by elapsed time;
2. generates CUDA control perturbations;
3. simulates thousands of dynamic-state rollouts;
4. queries the 3D ESDF with the swept oriented physical footprint;
5. rejects physically infeasible rollouts and applies strong soft clearance
   exposure costs to the remaining rollouts;
6. computes the weighted control update;
7. limits the first control relative to applied-control feedback;
8. reconstructs the selected nominal horizon on the host;
9. uses the final control slots of that same path for dynamically bounded
   deceleration, so the endpoint has zero translational and yaw velocity without
   adding samples beyond the configured duration;
10. validates the complete finite path before publication.

MPPI optimizes a short receding horizon. It does not publish a long mission
path for open-loop execution.

## 7. Post-Update And Route-Availability Checks

The reconstructed horizon is validated against the physical occupancy and the
configured flight envelope. Every state must retain enough vertical stopping
room under the configured acceleration and jerk limits, not merely lie inside
the numeric altitude interval. In no-static mode, the newest timestamp-aligned
raw lidar returns additionally validate the complete finite path, independently
of persistent-memory integration latency. A path that intersects raw occupancy
or cannot remain inside the flight envelope is not published. The planner moves
the start of the in-path deceleration earlier until the path validates; it never
appends motion after the finite endpoint. Critical or planning clearance exposure
affects cost and diagnostics, but cannot independently reject motion or latch a
hold.

A failed replacement update does not invalidate the previous path by itself.
The planner first checks its remaining timed trajectory using raw occupancy, the
full swept footprint, and fresh direct lidar returns. The already published path
continues without republishing when that trajectory remains valid. If it does
not, the planner may re-simulate the unexecuted controls from the current state,
reshape the arrival profile in the remaining duration, and validate the
complete rebuilt path. The arrival profile starts from the control being
applied now: a jerk-limited ramp from that control to the deceleration, a hold,
and a ramp back to zero, so a profile rebuilt every tick carries the
deceleration already reached forward instead of releasing it and ramping in
again from zero. The rebuilt command starts at the current timestamp, but
its deadline never exceeds the previous `valid_until`.

Route validity is checked separately. Every non-terminal execution plan includes
a certified braking tail and admits motion only while its remaining route
reserve covers stopping, measured planning latency, and required overlap. The
braking tail is the earliest stop along the command horizon the world admits:
the stop that begins at once where it clears, and otherwise the first stop
that follows the horizon's own turn away from the evidence a straight stop
would run into — the last candidate is the horizon itself, which ends at
rest. A plan whose horizon was certified is therefore never refused for the
straight stop it would not fly; that refusal used to turn a valid turn beside
a wall into a certified stop and a hold. If no
physically executable route remains, the planner latches the current admissible
position and publishes `no_executable_route` hold horizons until a replacement
route is atomically accepted.

### Stopping A Moving Vehicle

A stop is the vehicle's own physics rather than a route action: a finite braking
trajectory that starts at the exact current state, ends at rest, and is
validated against the flight envelope, the dynamics, and the swept body versus
raw occupancy with the live contact exemption. It carries no route, no adherence
corridor, and no route certificate, which is exactly why it stays available when
the route machinery can produce nothing. `ExecutionSupervisor3D::prepareStop` is
its single entry point; the plan state it installs is `kStopping`.

Every situation that would otherwise leave a moving vehicle without a plan asks
for a stop: physical evidence against the resident path, a lifecycle event that
ends that path's claim on the vehicle, and the loss of a lease that can no
longer be continued. Physical evidence that forces a stop also requests the
resident route's successor at that moment, latched once per route generation:
the search anchors at the vehicle while it is still braking, and the successor
is ready when the stop is finished instead of being requested only then. One
recorded run spent a full second holding after every such stop for exactly
that reason. Retention keeps its one job, continuing a path that is
still executable, and delegates braking to the stop
(`braking_delegated_to_stop`) instead of rebuilding a braking tail out of the
path that was just invalidated. Only the offboard's local position latch remains
behind the stop, and only for a genuine loss of the planner.

A route takes the vehicle back from a hold wherever the vehicle actually is.
Only evidence order gates that takeover. Requiring the route to begin within
the hold's own position tolerance was tried and withdrawn: a held vehicle
drifts within the position error its controller holds it to, and once it had
drifted past that tolerance the hold could no longer be refreshed at its own
stale position either. One recorded flight hovered for the remaining three
minutes of its mission a third of a metre off its hold, refusing every
certified route with `finite_execution_conflict`.

A stop never survives its own completion. It is finite by construction: once
the vehicle rests, the execution is revoked exactly as it is at a captured
goal, the offboard holds the position the vehicle is at, and the next certified
route activates from the revoked plan. Until then a resident stop that is
still executable is the answer to every further request for one: it is
reported as the resident owner continuing, never as nothing published. A stop
plan, unlike a resident route, admits a revocation, and reporting the current
stop as nothing published let one recorded flight fall through to that
revocation a third of a second into its stop; the braking vehicle was handed to
the offboard's blind local hold and met, at the hold's own speed, the wall the
stop had been braking for. That hold now brakes before it holds: while the
vehicle still moves, the setpoint it is pinned to carries a zero velocity and
the stack's own braking acceleration against the vehicle's velocity
(`unavailable_path_braking_acceleration_mps2`), and only a vehicle at rest is
held by position alone. The braking is full from speed and proportional near
rest — the acceleration that brings the residual velocity to zero over
`unavailable_path_braking_response_s` — because full braking against a
residual of a few tenths of a metre a second throws the vehicle the other way:
one recorded flight rang between the two for a second and a half at half a
metre a second, never below the rest tolerance, and walked forty centimetres
into the wall it had just stopped for. The position it is pinned to survives a horizon that
takes the vehicle nowhere: the pin is judged against the vehicle when the hold
is next needed and kept while the vehicle still stands within the stationary
tolerance of it. Re-pinned at each revocation instead, a run of short-lived
horizons walked the hold a few centimetres at a time, and one recorded flight
ratcheted twenty centimetres into a wall it had come to rest a hull's width
from, while supposedly holding.

A stop the commit refuses because what the planning tick captured aged while
the tick ran (its input older than the limit, the previous control's evidence
no longer current, the objective replaced) is prepared once more from the
newest navigation sample, the current objective and time, certified against
the newest world and committed through the same checks (specification K86).
Without it the moving vehicle went to the offboard's local hold with a
certified stop in hand: 2673 times in the counted flights kept on 2026-11-17,
three stops at 5.7 to 11.5 m/s in one open-sky flight whose tick reached its
stop 208 to 224 ms after its input. Where the resident control's feedback
makes no input for the second attempt (its source stamp after its receipt, the
two nodes' clocks a simulation step apart), the attempt takes the measured
acceleration. A stop whose navigation, offboard session, path or rest refused
it is not retried. Its measured-acceleration evidence needs the linear part
only: it brakes from the linear acceleration with a body the same at every
heading.

A vehicle at rest after a fail-closed revocation is then rearmed the way it is
at a captured goal. The local hold knows nothing about obstacles and produces
no applied-control witness, so a successor route could not commit against it
until the acknowledgement grace ran out; the certified stationary hold the
rearm grants is a pinned position the evidence was checked against and an
owner the successor activates from at once. The rearm applies every check the
goal rearm applies except the ones that name the goal -- the capture latch, the
goal identity, the goal radius -- and the hold carries the revocation's reason
rather than a goal capture; the witness it commits on is the state identity,
a revoked and empty plan with no owner or control and a hold whose input is
the vehicle's own state. Before it, every such rest went to the offboard's
local hold, because an explicit transfer has no resident evidence to certify a
hold on a revoked plan against (`validation_world_unavailable`, four to six
times a run). A position setpoint by itself brakes at whatever the
position loop makes of a zero error: measured, a vehicle handed such a hold at
1.9 m/s took nine tenths of a metre to stop, half the deceleration every
stopping distance in the stack assumes, and met the structure it had been
stopped for. A vehicle that is already at rest when
physical evidence ends its path's claim has no stop to fly, and a revocation
cannot be committed while the route stays resident — the plan a suspension
leaves is not publishable. Nothing then reached the offboard, which kept
flying the last horizon it had accepted, certified before the evidence that
had just invalidated it, to that horizon's rest point; one recorded flight
ended against a wall that way. The rest position is held explicitly instead
(`EXECUTION_HOLD rest=true`): a stationary hold supersedes the stale horizon
on the wire, and the next certified route takes the vehicle back from it. That
hold carries the trajectory revision of the execution it took over, and the
route's trajectory is numbered after whatever owns the vehicle
(`ExecutionPlan3D::ownerTrajectoryRevision`): the execution it replaces, the
stop it takes the vehicle back from, or the hold's source. Numbering it as if
nothing had owned the vehicle kept one recorded flight resting for half a
minute with a certified route pending (`finite_execution_conflict`). A route
may also take the vehicle back while the stop is still braking, so no approach
to any obstacle is ever withheld. Stopping is not a route state, so the stop's length follows the
vehicle's state and the full deceleration authority of its dynamics, not the
guaranteed deceleration the speed policy plans routine braking tails against
(a stop shaped to that softer vertical figure once stretched a descending
vehicle's brake to five metres and rested it below the floor it was diving
towards), rather than the controller's
control count, and its profile is shaped against the same integrator that
validates it, including the shedding of an inherited excess above the speed
cap.

The swept body a stop is certified against is the policy's clearance envelope
first. That envelope keeps clearance the vehicle may already have lost: the
evidence that ended its path's claim was confirmed beside that path, or ahead
of it, and a braking sweep that starts there cannot always keep the margin. A
stop is the last motion the vehicle can be given, so when the envelope's sweep
meets occupied evidence (`raw_collision`, `latest_sensor_raw_collision`) the
same trajectory is certified again with part of that clearance given up, a
quarter of the margin at a time down to the physical body
(`clearanceReducedFootprint`, `StopExecutionCertification3D::clearance_reduction`).
The first rung that sweeps clear is the one flown, so the stop keeps every
metre of margin the evidence leaves it. Dropping straight to the bare hull was
tried and is not enough: the margin the envelope carries over the hull is the
allowance every executed trajectory has for its own tracking error, and a
recorded flight overran the rest point of a hull-certified stop by half a metre
and met the wall beside it. A stop the envelope refused and nothing replaced is
how another recorded flight, still moving, flew its stale horizon into a wall.
The stop records the body it answers to
(`StopExecution3D::validation_footprint`, `clearance_reduction`) and stays
resident, and is revalidated on the wire, against that same body rather than
the envelope, so the envelope's failure does not derive a new stop every tick.
Other verdicts, a broken envelope or dynamics law, are not retried: no smaller
body satisfies them.

Where the vehicle comes to rest it stays, and a vehicle at rest drifts within
the position error its controller holds it to. The rest pose therefore keeps
0.35 m over the hull, and never less than the margin the envelope carries, even
when the braking path had to give some of it up (`rest_clearance_rejected`);
the 0.35 m is the autopilot's error against its rest setpoint at p95 (0.15 m
on the camera profile, 0.20 m on the lidar profile) together with the
estimate's slide within a rest episode at p95 (0.14 and 0.17 m), measured on
the acceptance flights of 2026-09-25, and it covers the largest rest error seen
(0.32 m); the envelope's own margin, 0.27 m, covered the p95 alone. A rung
refused for it is
one a narrower body may still clear, so the ladder carries on. A vehicle
already inside that band is exempt: it is where it is, and refusing it a stop
would leave it on the horizon the evidence has just invalidated. One recorded
flight came to rest a tenth of a metre from a wall on a hull-certified stop,
drifted a fifth of a metre while holding, and met it.

When no rung of that ladder sweeps clear, the stop is refused and the hold
flow answers with the rest hold, the revocation or the resident owner,
whichever the plan admits. A moving vehicle has no rest hold to fall back on,
so the revocation is the last thing left to publish, and it must always have a
plan transition to commit. The suspension it prefers keeps the certified route
for a successor to resume from and is admissible only while the plan still
follows that route; a plan that has already moved on refuses it, and giving up
there published nothing at all. Every recorded flight showed the same shape:
the node decided to revoke while the vehicle carried three to five metres a
second, no message reached the offboard, and it went on flying the horizon
whose evidence had just invalidated it — one of them into a structure a second
later. The revocation is therefore committed as a revocation and never as
a suspension. The suspension keeps the certified route for a successor to
resume from, but the plan it leaves is deliberately not publishable, and an
authority transition is committed only to a publishable plan: every suspension
the revocation offered was refused, and it returned with nothing sent. The
route the plan was holding is lost and the search replans from the hold, which
is the price of telling the vehicle the truth about the horizon it is flying. Certifying the brake anyway, with the hull's
occupied-evidence verdict tolerated, was tried and withdrawn: the contact the
vehicle already has is exempt through the proprioceptive seed, so a verdict
that survives that exemption is evidence ahead of the vehicle, and a
trajectory whose sweep enters evidence ahead is a commitment to meet it. One
recorded flight was flown, at five metres a second, into the wall its stop had
been refused for by exactly such a certificate.

The liveness monitor compares predicted and actual full-3D route progress.
Persistent prediction without real movement can reseed the MPPI nominal controls
and, when explicitly enabled, request release and repair of a stalled route.

## 8. Horizon Publication And Execution

The production node publishes the execution horizon immediately after planning
and safety evaluation. RViz, INFO summaries, and JSONL diagnostics run outside
the control-critical publication path. JSONL writes have a configurable rate and
batched flush period; a bounded recent-record ring is dumped when a collision
episode begins.

Offboard consumes the fresh horizon, interpolates by timestamp, and emits PX4
trajectory setpoints. The finite path reaches zero velocity by its deadline;
offboard then holds its terminal point instead of extrapolating motion.

A planned horizon carries the planner's renewal promise (specification K89):
how long, by the planner's own last intervals, the next horizon takes to
come. What the promise takes over its floor of 0.2 s the speed policy charges
as reaction latency in every stopping law of section 4, so a planner that
renews slowly flies as slowly as its braking contract then holds, and past
1.0 s the sensor-braking bound is nought and the vehicle rests until its
ticks return. Offboard brakes a planned horizon held past its promise
([`drone_control.md`](drone_control.md), "The Renewal Promise").

## 9. The Survey Mission Layer

Roadmap item 34, specification F20: a layer above the planner that chooses
its goals, as the return home of item 19 does, and nothing else. It is
`survey_mission_node` (`drone_city_nav/src/survey_mission_node.cpp`, the
logic ROS-free in `survey_mission.{hpp,cpp}`), started by the launch
argument `enable_survey_mission` (the runner's `MISSION_TYPE=survey`), which
reads the obstacle memory as the mission monitor does (the raw snapshot and
its deltas), the vehicle's pose from the autopilot, the planner's route to
its goal (`NavigationProgress`) and the monitor's events.

- **A frontier** is an observed free cell in the flood's box (the volume
  the scenario orders, `survey_volume_m` in the map frame, and 40 m round
  it) with a face neighbour that is unknown, holds the body (no occupied
  cell within 0.55 m, inside the envelope's band of heights: K16's rule) and
  leads into the volume: inside the volume, a neighbour inside it; outside
  it, a neighbour no farther from the volume than the free cell and within
  the sensor's reach of the volume, so that a way round the outside, which
  runs along the volume before it turns in, is followed where the sensor
  can look into the volume from (frontiers read inside the volume alone
  covered 0.763 of it, the parts reached only round the outside unseen; the
  lidar set now covers it whole, r3166 to r3168; an entrance alone, unknown
  strictly nearer the volume, found nothing new, r3157). A hole a ray
  left in a wall or a floor, or the unknown under the band, is no frontier
  (r2758: 20 of 22 clusters on wall holes; r2807: tens of thousands of
  frontier cells and no end). The volume's face is not a frontier. Frontier
  cells cluster by 26-connectivity; a cluster under
  `frontier_cluster_minimum_cells` (8) is noise. A cluster wider than the
  sensor's reach is divided by the reach's cube, each part with its own
  vantage (r3169: one cluster of 32 thousand cells through the whole hall,
  its one vantage saw nothing). Unknown in a pocket, a face-connected piece
  smaller than the body's ball of cells (33), makes no frontier (r3225: the
  voxels the moving layer returns to unknown by ones and twos, 616 clusters
  chosen and no end).
- **The reachable component** is the flood of K16 from the vehicle through
  the cells the body fits in, unknown included, inside the volume and 40 m
  round it, in the envelope's band of heights, under a voxel budget; a
  second flood runs through the observed free cells alone. A reading from a
  vehicle outside that box, or whose budget ran out, decides nothing; one
  whose component is under a hundredth of the largest seen is pinched (the
  body's sphere between a floor and a ceiling the latest deltas drew) and
  the vehicle rises 2 m before anything is decided (`SURVEY_RISE`).
- **The vantage** of a cluster is the observed free cell with observed free
  space round it, a cylinder 0.8 m to the sides, 1.5 m below and 0.8 m
  above, reached through what was seen and with a line of sight through
  observed free space to the cluster's frontier cell nearest its centroid
  (a frontier under a floor has no vantage over it, r2818; a centroid lies
  off a curved frontier, r2819), nearest the point the standoff
  (2.5 m) short of the centroid on the vehicle's side, within 3.5 m of it,
  else nearest the centroid within 6 m; a cluster with none waits. The
  vehicle looks only from where the sensor has been, high enough over a
  floor that the lidar-inertial estimate's height error does not set it on
  it (r2807: a vantage 0.6 m over an unobserved floor ended on it; r2808:
  the estimate 1 m over the truth a metre above the start's pad), and a
  corridor two metres wide holds one (a ball of 1.5 m held in none, and the
  corridors' frontiers waited unseen, r2810).
  The next frontier is the one nearest by the route through the observed
  free cells, measured on the recorded flights against the largest unknown
  behind and the straight line (step 1's table); when the planner's own
  route to the chosen vantage is over three times that and 10 m more, the
  frontier is deferred behind a nearer one and stays a frontier.
- **The goal** reaches the planner on the operator's channel (K31, `goal X
  Y Z`), sent until the monitor's event echoes it: the monitor publishes the
  `NavigationObjective`, and in its survey mode (`mission_type: survey`) a
  goal reached is `SURVEY_GOAL_REACHED`, a hold for the next, not the
  mission's result; a new goal and the return start the admission of
  acknowledgements over (r2805: the start's acknowledgements read as stale
  after the survey's goals). A goal proven unreachable is not given up for
  home: the survey's goals are the survey's business.
- **A frontier disappears by measurement alone** (I3): its cells observed
  (fewer than a tenth left); the body passed through its unknown neighbours
  (within the body's radius of a position flown); the sensor's field held
  that cell from within the standoff and the capture radius for a second,
  along a line of sight through observed free space past the lidar's
  minimum range (`looked_at`; a frontier cell so held is looked at too, and
  the cells within a metre of it: the look's footprint); at the vantage, with no look in 5 s, the vehicle passed
  through the far vantage beyond the centroid, an observed cell
  (`looked_at_on_pass`), or, with none there, stood the wait
  (`looked_at_from_vantage`); the planner had no executable route to the
  vantage for 30 s (`unroutable`), or its way led the vehicle out of the
  flood's box (`left_domain`): by the planner's own map the cluster lies
  outside the reachable component. There is no list of frontiers tried.
- **Outside the box** no reading places the vehicle, so none chooses a
  frontier or ends the survey: with no cluster chosen, a vehicle outside
  the box or one the latest reading did not place is called back to the
  last vantage it reached (before the first one, to where the survey chose
  its first cluster), once until a reading places it again
  (`SURVEY_RECALL`), and the readings go on from there (r4255, r4256:
  without the call the planner flew on to the last vantage through 1.0 and
  1.4 km of a cave's tunnels). The point is one the vehicle has stood at,
  off the walls; the last pose inside the box lies on its face and
  wherever the way crossed it (r4261: a hold of 172 s within a wall's
  clearance, and a contact).
- **The end**: a complete reading with no frontier, or three complete
  readings in a row with frontiers but no cluster that has a vantage, is
  `SURVEY_DONE` (a vantage comes and goes with the vehicle's position and
  the latest observations: r3153 ended at 0.88 of the volume on one reading
  while the next found two; a chosen cluster is likewise kept for three
  readings without a vantage before it is `unreachable`, r3161); the survey
  sends `home`, the monitor gives the goal up for
  the start by the own track (K20), and the arrival there is the mission's
  success (`survey_home`), landing and disarm as any mission's (K30). The
  battery's return (K32) ends the survey the same way, by the monitor alone;
  the survey stops commanding at the monitor's first result or return event.

**The survey's map** (roadmap item 11, specification K67): the memory's last raw snapshot of the volume is
persisted by `tools/survey_map.py` as a static map artifact in the stack's own format (the occupied cells, the
observed cells beside them, a manifest with the environment's collision geometry, the run, the commit, the frame
and the coverage) and validated against the world's truth voxelization by `tools/survey_map_check.py`
(coverage, alignment, displaced surfaces, raw collision). A flight starts from such a map with
`MEMORY_PRIOR_OCCUPANCY_3D_PATH` (specification K71): the obstacle memory lays the map's occupied cells as its first
content before the first scan, a hit confirms a cell and the free rays of four scans free it, and the planner
stays in no-static mode (`./scripts/sim_urban_point_to_point_in_volume_headless.sh`).

Every reading and decision is a log line: `SURVEY_READING`,
`SURVEY_FRONTIER chosen|observed|looked_at|looked_at_on_pass|looked_at_from_vantage|pass|deferred|unreachable|unroutable|left_domain`, `SURVEY_RECALL`,
`SURVEY_RISE`, `SURVEY_COMMAND sent|accepted`, `SURVEY_DONE`, `SURVEY_STOPPED`.

## Removed Legacy Stages

The production runtime no longer contains:

- grid A* path publication;
- corridor construction;
- post-corridor trajectory optimization;
- separate turn smoothing;
- partial-replan races;
- legacy partial-path prefix/suffix races;
- uncertified safe truncation;
- planner/prohibited inflated grids;
- inflation relaxation or escape tunnels;
- the legacy speed planner and terminal-capture path lifecycle;
- 2D/3D risk-lattice, online-topology, semantic-frontier, and strategic
  arbitration route producers.
