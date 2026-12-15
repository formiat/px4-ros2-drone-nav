# Persistent Route Repair And Receding-Horizon Execution

Production navigation separates persistent strategic route ownership from the
short executable horizon. It does not use the retired full/partial A* repair,
risk-lattice replacement, or online-topology arbitration protocols.

## Persistent Strategic Route

`PersistentDStarLitePlanner3D` is the only production strategic route producer.
It keeps search state across compatible raw-world revisions and incrementally
updates affected graph vertices when occupied voxels change. Unknown space is
traversable and contributes neither a hard gate nor a cost.

The world-fixed graph keeps all minimum-resolution 26-connected edges and adds
aligned 2x/4x overlays by configuration. Exact raw swept-footprint checks lazily
admit every edge, so an open region can be crossed with few states while a narrow
passage remains reachable through the complete fine graph. Occupied updates
invalidate only cached edges whose endpoint reach can intersect the changed raw
cells.

`RouteExecutionManager3D` preserves the mission intent and solely owns the
accepted immutable route plan, full-3D progress, pending successor, and certified
reserve. It also publishes the resident plan, controller lease, exact versioned
execution input, and matching applied-control evidence together as one immutable
`CommittedExecutionAuthority3D`. Readers capture a single atomic pointer, and
writers replace it only when the exact expected authority is still current.
Ordinary world updates do not replace a still-valid route. Planning starts from
the current mission coordinate or from a certified future stitch station;
vehicle yaw is never a strategic search constraint.

### The First Route

A vehicle without a route asks for a search once per observed world. That
search holds no replan gate, so the gate cannot retire it: the route that ends
it is the one that becomes resident, however it was found. Until then the
search's own continuation is queued straight after every planner update, so
the planner searches continuously instead of spending one budget per observed
world and idling until the next one arrives, and a later world request finds
the continuation already queued and leaves it in place. Judged by the gate it
never held, the initial search used to end after every update; the planner
ran for a fraction of each second while the vehicle held at the start.

The search starts as soon as the vehicle's position and velocity are
authoritative — the authority world construction needs — rather than waiting
for the heading and yaw-rate authorities that only execution needs. Judged by
the full contract, the first search began when the heading settled at the end
of the takeoff climb, and the vehicle held at the start for a search it could
have run during the climb; the search now runs from the climbing vehicle,
rebasing its start as the vehicle rises, and the route is activated once the
execution contract holds.

The goal anchor is a terminal of the feasibility search in its own right. The
search connects to the exact goal by a straight raw-valid segment from any
label within `persistent_planner_feasibility_goal_connector_reach_m`, and that
connector is priced into the queue like an edge. Within that reach the
endpoint clearances answer first: a node whose raw clearance and the goal's
together cover half the connector plus the body extent needs no sweep, and
only a connector they cannot affirm is swept. The reach itself is short
(twelve metres in the urban profile): sweeping a connector of tens of metres
from every expansion in reach made the last stretch to the goal the slowest
part of a search, whole seconds of hold beside a goal the frontier had
already reached. The connector of a candidate being extracted is always
swept on the resident world. It is not owed, though: the
exact goal may be a point the body cannot occupy — a goal set beside a wall —
while its anchor, the nearest admissible lattice node and within the goal
tolerance by construction, is reached by lattice edges exactly as the ranked
search reaches it. Demanding the connector anyway left the search exploring
the whole reachable lattice around a goal it stood a metre from, exhausting
and restarting: five seconds in one recorded flight, fifteen in another, two
minutes in a third, while the ranked search, which ends on the anchor, was the
only branch that ever finished. Where no connector clears, the route ends on
the anchor — or on any other expanded node within the goal tolerance of the
mission goal: the vehicle captures the goal from anywhere inside that radius,
and a node the search expanded is one the body can occupy. The anchor alone
was not enough once the world around the goal filled in: the anchor a refined
goal connection chose could lie behind evidence the lattice edges could not
pass while nodes a metre from the goal were reached and passed by, and the
search explored tens of thousands of nodes to exhaustion beside a goal it
stood in reach of.

The first node expanded inside the tolerance is not the route's end at once,
though (specification K117). It lies at the tolerance's edge, the vehicle
that rests there is captured there, and the search is retired with its first
route resident, so nothing looks for a nearer end afterwards: one recorded
survey's route ended 1.67 m from a vantage the next search reached exactly,
and with the estimate 0.47 m off the vantage was acknowledged 2.36 m from it
by the truth. From that node the search goes on toward the anchor for at most
256 expansions (`kNearerTerminalExpansions`) and ends on a connector that
clears, or on the anchor; the bound spent, or the frontier emptied, it ends
on the nearest node it expanded inside the tolerance. The bound is what keeps
it from the exhaustion above. `tools/route_ends.py` reads from a flight's log
where the first and the last route to each goal ended.

## Successors And Suffix Repair

A non-terminal route must retain enough certified suffix for:

```text
stopping_distance + speed * measured_p99_planning_latency + certified_overlap
```

Successor planning begins before that boundary. A successor is compiled and
certified independently, then spliced only where the old and new immutable
geometries have verified overlap. A compare-and-swap conflict requests a fresh
snapshot; it does not clear the current owner.

When newer raw occupied evidence intersects the unexecuted route, validation
keeps the valid prefix and repairs only the affected suffix. If repair cannot
finish before the braking boundary, ownership transfers to the already certified
braking plan. Only exact raw collision evidence may report `raw_collision`;
unknown labels, distance-cache boundaries, or a failed search may not.

## Local Horizon Updates

GPU MPPI recomputes a finite local horizon at the configured control cadence
using:

- the jointly captured pose, velocity, and applied control;
- the exact immutable route geometry and tracking-error tube;
- a coherent CPU/GPU world generation;
- latest raw sensor evidence for final swept-footprint validation;
- the previous control sequence as a warm start.

Route geometry, nominal finite horizon, braking fallback, raw-validation
certificate, owner identity, versioned input, applied-control evidence, and all
evidence revisions cross the publication boundary as one atomic committed
authority. A mixed generation or stale owner fails closed.

Only a fresh timestamped `MppiTrajectoryHorizon` is executable. Offboard tracks
its position, velocity, and acceleration feed-forward and publishes exact applied-
control feedback. A finite path contains its own terminal deceleration; after the
last zero-velocity sample, offboard holds that same terminal position.

## The Planner Update Budget

One planner update runs, in order: change scheduling, affected-vertex repair,
the feasibility search (only while no route is held), the D* Lite
shortest-path search, and the execution-time refinement. They once shared the
update first-come, and between them the stages that ran first took all of it:
D* Lite was measured expanding nothing in over half the recorded updates, and
105 of 166 published routes came from the unranked feasibility branch.

The tail of the update is reserved for the persistent session
(`persistent_planner_guaranteed_spatial_search_fraction`), and the
execution-time refinement is guaranteed a share of the update's expansions
(`persistent_planner_guaranteed_refinement_expansion_fraction`) rather than
only what the spatial search leaves. Without the second one the refinement runs
only while D* is idle, and the refinement is what turns a first-found route
into a ranked one.

The refinement itself runs only while an incumbent is held. It improves one,
and with none held it has nothing to improve while the vehicle needs a route
rather than a better one: its guaranteed share then goes to the repair and the
feasibility search. One recorded flight spent two seconds without a route
while the refinement took up to nineteen hundred expansions an update and the
feasibility search, which was finding the routes that flight actually flew,
took a hundred and fifty.

A route released as blocked and replaced from the vehicle, rather than
stitched onto its own certified prefix, is a route the vehicle cannot follow
at all: the search drops it as its incumbent and starts from the vehicle.
Kept, it left the search improving a route nobody could fly while the
feasibility branch that finds the replacement stayed idle, and recorded
flights waited one to three planner updates for a successor at every such
block. A stitched replacement keeps the incumbent, because its prefix is
exactly what the vehicle is still flying.

A route the session has resolved is published as it stands whenever the
planner holds no incumbent (`spatial_search` in the candidate source). The
refinement treats that route as its anytime bound and returns a path only when
it beats the bound, so with nothing to improve on the resolved route reached
nobody: a vehicle whose route had just been retired waited for the feasibility
search to find one of its own while D* already had one, and one recorded
flight held for three seconds that way. The refinement improves it from the
same bound as before.

Mapping an update's occupied changes onto the session's vertices is the
session's own bookkeeping, and on a scan it covers thousands of cells. Measured
on one recorded flight it took the whole update on every fourth one, leaving
the feasibility search three expansions instead of a hundred and thirty, and
the vehicle waited five and a half seconds for a route the search was finding
at a tenth of its usual rate. While no route is held the scheduling therefore
runs behind that search, later in the same update: the labels it marks are
repaired one update later, and a vehicle without a route needs the search that
finds one more than it needs the session current a tick sooner. The search
reserves what the scheduling last cost, a decayed maximum, so running it first
never pushes the update past its own budget; without that reserve one recorded
flight's planner p95 rose to 225 ms against a 200 ms bound. With a route held
the order is unchanged.

The repair runs before the feasibility search, not after it. The session's
labels are only as true as its repair queue is short: with repairs pending, D*
reports its shortest path complete on labels the world has already moved, the
refinement then searches from that answer, and the reserve meant for the
session goes to a refinement of a route that is not there. With the repair
after the feasibility search, and its deadline clamped to the same point the
feasibility search ran up to, the repair received nothing at all while no
route existed — the situation it exists for; one recorded Urban run held
4,118 pending repairs for 540 s without processing one. While a route is held
the repair takes half the update and the search the rest; while none is, the
repair is bounded by half the session's reserve, so the feasibility search
still gets most of the update for a first route.

Every share is a share of what is left when its stage starts, never a point
on the clock. Change scheduling is not budgeted — it has to see every change —
and on a fresh scan it runs long; a feasibility deadline fixed at the reserve
boundary then fell before the search began, and a vehicle without a route
waited on D* alone for the first route. The feasibility search keeps the
session's reserve out of what remains when it starts
(`persistent_planner_maximum_feasibility_compute_time_ms`, capped at a third
of the remainder) and takes the rest.

An update that begins with no route held is given a shorter budget than one
that begins with a route (`persistent_planner_maximum_no_route_compute_time_ms`,
capped by `persistent_planner_maximum_compute_time_ms`). A route found inside an
update reaches the vehicle only when that update ends, so the update's length is
the wait: with a hundred and fifty millisecond update the vehicle waits up to
that long after the route already exists. Almost none of an update is fixed
cost — measured with no route held, an update spent 1.5 ms installing the world
against 105 ms of search — so harvesting the same searches two or three times as
often costs the searches almost nothing and cuts the wait by the same factor. A
vehicle with a route can wait for a better one; a vehicle without one cannot.

Seeding the refinement with the feasibility route — so that it would improve it
directly — was tried and does not work: the refinement treats its seed as an
anytime *bound*, so a feasibility seed makes it declare at once that it cannot
improve on that route by the admissible margin, and it never expands. What
makes a ranked route exist is the budget, not a different seed.

## Choosing Between Candidates

The planner keeps one incumbent and replaces it when a candidate is better on
ranked execution time. Two rules shape that comparison.

A candidate that leaves the vehicle's own position on a different heading than
the incumbent turns the vehicle around and discards the motion it already has.
Such a candidate must be better by
`persistent_planner_continuity_improvement_margin_s`; one that continues the
same heading replaces the incumbent as soon as it is better at all. Only the
first segment matters, because that is the part the vehicle is flying now.

A release reason no longer discards the incumbent. A route released as blocked
is blocked at one station, not everywhere, and throwing it away restarted the
search from nothing: the feasibility branch then published another first-found
route, which the next observed voxel blocked in turn — the churn that gave
routes a median life of under two seconds. Evidence decides instead: the
incumbent is re-validated against the current world every update and reset when
it no longer clears the body, which is the same outcome whenever the block is
real and on the part still to fly. A consumer that could not enter the
incumbent it was delivered says so through the rejection sequence, and that
does drop it — the incumbent, not the feasibility labels. It drops it only for a refusal the raw
world decided, and only when that refusal lies inside what the vehicle is
committed to: the departure leg it flies at hover, and the certified overlap a
successor has to splice onto. A compile refusal is the world's verdict only
when a segment's swept hull is what the evidence refused; every other reason
is the pipeline's own -- a route that never arrived, a tracking world that was
not current, a fingerprint that did not match -- and one recorded flight lost
its route to twenty-four compiles that had no route to compile at all. A refusal beyond that is a block ahead like any other, the route is
still enterable, and the search repairs the blocked part against the world it
re-validates every update; one recorded flight dropped its incumbent to a
refusal twelve metres ahead and stood for nine tenths of a second while the
feasibility search explored its way back out to twenty-five. That holds only
while the vehicle is flying a route the refusal lies ahead of: a vehicle
holding no route has nothing to enter, the refused candidate was its only
offer, and keeping it as the incumbent left the feasibility search idle while
the compile refused the same route on every update until the world happened
to change — over a second per hold in recorded flights. The labels are
validated lazily against the resident world, which the consumer's evidence
reaches through the raw overlay, so the chains through the block are dropped
and re-parented where the search next touches them and the next candidate is
extracted from what was explored. Restarting the search from nothing cost one
to two seconds per rejection and, whenever the world had not changed, found
the same first route again.

Admission applies the same idea once more, against the route the vehicle
actually has. A successor that reaches the same mission goal as the resident
must be materially faster than it; a release as blocked or diverged waives
that, because a route the vehicle cannot follow is no base to improve on. The
base has to be one the vehicle is following, though: a route the plan keeps
while the vehicle brakes on a continuation stop, or holds with no executable
horizon, is not. Measured against such a route, one recorded flight refused a
successor for being two hundredths of a second slower while it had nothing at
all to fly. A pending certified route stays a base worth improving on, since
the vehicle is about to fly it.

A route the vehicle is not advancing on is released as blocked. The stopping
law holds the reference speed at zero while the block sits inside its margin,
and the vehicle then stands on a route the searches keep trying to repair:
one flight stood three minutes that way, sixty metres from its goal, with the
block five metres ahead, every stage of the planner idle behind an incumbent
it could not use, and the hold metric reading it as a vehicle with a route.
A route that ends short of the goal ends wherever the search ran out, and the
vehicle rests there for the same reason: another flight stood four minutes at
the end of a recovery route. Whichever law is holding it, standing still for
three seconds while carrying a route is the same verdict, and it releases the
route so the searches start again from where the vehicle actually is and the
escape fill and the retreat can run at all. A captured mission goal is not
this: that is where the vehicle is meant to rest.

A request from a vehicle without a route retires the in-flight search that has
delivered nothing, once that search has run for the failed-search retry
interval. A search that has published a candidate is improving on it and the
release does not wait for it; one that has published nothing is what the
vehicle is waiting on, and it keeps every later request deferred behind it.
Its labels are seeded on the world and the pose it opened with, and a
stationary vehicle never moves them, so a session that has produced nothing
for a whole interval will most likely produce nothing on the next one. One
recorded flight stood for five and a half seconds while such a session ran
on, its own requests reported as `deferred_replan_in_flight`, and the fresh
session that eventually replaced it found a route in its first update. The
bound is measured in the search's own units -- five planner updates at the
measured p95, capped by the failed-search retry interval -- because a
first-found route takes a handful of updates wherever one exists; read as a
whole second of wall clock instead, one flight spent three of them retiring
two sessions in turn.

A route blocked far enough ahead is replaced onto its own certified prefix.
The replan carries the incumbent as the successor's continuity base
(`RouteLifecycleReplanSnapshot3D::active_route`, `route_projection`,
`blocked_station_m`) with a stitch limit one certified overlap short of the
block (`PlannerSearchContinuityBase3D::stitch_limit_station_m`). Where the
stitch may lie is the vehicle's own motion at both ends: ahead of it by the
distance covered while the search runs plus the path it would need to stop,
short of the block by that same stopping path, so the frozen prefix is still
in front of the vehicle when the successor arrives and there is room to turn
onto it. Read as one certified overlap at each end instead, the rule asked for
a block seen sixteen and a half metres ahead, and blocked cells are found four
point nine metres ahead at the median over four urban flights: the stitch
never applied, every blocked route was replaced by a search from the vehicle,
and the vehicle stopped for it. The successor is searched from the stitch,
with the
incumbent's own velocity there, the certified prefix is frozen and the
executor splices onto it, exactly as an extension does. A successor that
leaves the stitch on another tangent is joined by a short curve onto its
own geometry; the curve has to be flown without a stop, and
only the curve: a corner farther along the successor is flown as the
stop-and-turn any route corner is. Where the connector meets the successor
is itself a choice. The successor leaves the stitch on whatever heading its
first lattice edge takes, and a curve onto a heading two metres in that
turns away again cannot be flown without a stop, so the join walks along the
successor -- two metres, four, six -- until it meets it where it has settled
onto its direction. The configured station is tried first, so an ordinary
stitch keeps the shortest connector it has always had, and only a refusal
the successor's own geometry caused is worth another station. Read as a ban on stop-and-turns anywhere
in the stitched route, the rule refused four stitched replacements in five
over four urban flights, each refusal retiring the search and searching the
same stitch again while the vehicle flew on toward the block. A block inside that
reach leaves nothing certified worth keeping and the replacement is searched
from the vehicle as before (`stitch_fallback_to_vehicle`). Measured over
three urban flights, more than half of the controller's candidate rejections
came within two seconds of a route replacement and within four metres of its
start: a replacement searched from the vehicle turned it around, or sent a
vehicle descending into a hole climbing instead, and the horizon that still
carried the old intent swept the evidence beside it. The replan log reports
the limit as `stitch_limit_m`, -1 when the search starts from the vehicle.

Holding the first-found feasibility route back after such a loss — to give
the persistent search's repair a chance to deliver the shortest path past the
block before the vehicle commits to a detour — was tried and does not work.
Measured over three urban flights, the repair delivered inside a 1.5 s window
in fewer than one loss in five; the other losses ran the whole window with no
route at all, 45–60 s per flight of no-route holds, and route availability
fell from 99 % to 92–98 %. The feasibility route is therefore published as
found, and the repaired route replaces it through the ordinary candidate
comparison when it arrives.

## Published Route Geometry

Every published route — from the feasibility search and from the execution-time
refinement alike — goes through the same two passes before it is offered, and
the materialised route's corners are then filleted:

1. **Shortcut simplification.** A lattice zig-zag left in a route costs a
   stop-and-turn at every corner during execution. Each shortcut is raw-
   validated, and a shortcut is judged on the clearance-ranked execution time
   the candidates themselves compete on, not on raw travel time: judging it on
   travel time alone lets a shortcut buy seconds by dragging the route back
   against the wall the search climbed away from.
   A segment's ranking factor is the mean of the factor sampled along it
   (specification K118), so a segment costs what its metres cost and a route
   ranks the same however it is cut: scaled whole by its worst sample, the
   straight approach to a goal beside a wall lost to a way round of many short
   segments, and its shortcut back was refused.
   The ranking factor is sampled per segment and kept: a shortcut replaces one
   run of segments with one segment and leaves the rest, so only the new
   segment is sampled. Re-sampling the whole route's clearance for every
   candidate shortcut — a raw search of the occupancy for each sample — is what
   let one update take sixty times its budget. The pass, like the centering
   after it, stops at the update's deadline and publishes the route as
   simplified so far; the next update simplifies further.
2. **Clearance centering.** A lattice node lands wherever the grid puts it, so
   a route through a 2.4 m doorway runs within centimetres of the jamb:
   execution then has to crawl through it, and the first freshly observed voxel
   of that jamb blocks the route. Each interior vertex slides across the local
   route direction toward the clearance maximum, which in a passage is its
   middle. A move is kept only when it raises that vertex's clearance and both
   incident segments still validate against raw evidence, so the pass can never
   turn a valid route into an invalid one. Endpoints never move: the first is
   the vehicle's own position and the last is the goal. The clearance is
   measured to observed evidence only, so beside a wall that has not been
   scanned yet it grows without bound and its gradient points into the
   unknown; a vertex slid that way used to sit against the jamb or the lintel
   the first scan revealed, and the route was blocked there. A probe in
   unobserved space therefore contributes no gradient and a candidate in
   unobserved space is never taken: the vertex stays where the observed lane
   puts it. Unknown space remains traversable and free of charge — this only
   decides where an optional refinement may move a vertex.

`persistent_planner_clearance_centering_passes` and
`persistent_planner_maximum_clearance_centering_queries` bound the work, and
`PRODUCTION_MPPI_ROUTE3D` reports `clearance_centering=<moves>/<queries>`.

3. **Corner fillets.** Each corner of the materialised route is replaced by
   the widest quadratic fillet the raw swept body admits: the control distance
   starts at `static_route_corner_smoothing_distance_m`, bounded by the
   incident segments, and halves toward
   `static_route_corner_smoothing_minimum_distance_m` until a curve validates.
   The turn speed the curvature limiter admits grows with the square root of
   the radius, so a corner in open space is worth the wide arc, and a corner in
   a passage still gets the arc that fits instead of the stop-and-turn one
   fixed distance left it with whenever that distance did not clear.

## Lattice Resolution

The planner lattice is a dense integer grid at `minimum_horizontal_step_m` /
`minimum_vertical_step_m`, and its adaptive levels are *coarser* multiples of
that step. There is no finer level, and there cannot be one without changing
the representation: the Urban world at 0.5 m spacing is 58 million nodes, and
one of the several per-node arrays alone would be 232 MB, before the D* label
maps and the edge cache. A finer level confined to chunks near occupied
evidence therefore needs a sparse, chunk-local node set, which is a redesign of
the lattice indexing together with the edge cache, the occupied-change stamping
and the D* label storage.

Finer routing therefore comes from refining the *edges* rather than the nodes.
A level-zero edge whose straight node-to-node segment fails its sweep is not
blocked outright: the search probes `persistent_planner_edge_refinement_offsets`
points across the edge, perpendicular to it in the horizontal plane, for a
waypoint that clears the body on both legs. Both legs are validated by the
ordinary raw rule, so the hard criterion of what the body may touch is
unchanged; the refinement widens what the graph can express. The edge keeps
its straight-line cost and the waypoint is carried in every extracted path —
the D* path, the feasibility path and the execution-time refiner's — so the
route the executor validates is the one the search priced. A refined edge is
cached like any other and is re-examined when occupied evidence lands on
either of its legs: the change scheduling tests the geometry the vehicle
flies, not the straight segment, because the waypoint can lie a metre off it
and a voxel beside the waypoint would otherwise leave the cache admitting a
leg the sweep rejects. Refined edges are indexed by the chunks their legs
touch, as adaptive edges are, and tested from that index; widening the node
walk that tests straight edges by the waypoint offset instead tripled the
scheduling cost of every change.
`persistent_planner_maximum_edge_refinement_probes` bounds the sweeps one
update may spend on refinement: near occupied evidence most edges fail their
straight sweep, and unbounded the refinement would take the whole compute
budget. Zero offsets disable it.

Detours are for a vehicle without a route to its goal (specification K96,
since 2026-12-01): while the planner holds one, no fan is tried, within the
budget or after it, and a blocked edge is left owed. A detour is the tightest
way past what closed the straight edge, its waypoint 0.5 to 1.5 m aside,
above or below the edge's middle and admitted where the body just fits; when
every blocked edge was given one, the lidar set's routes left the lattice's
levels for them, and two flights of ten in the finals world followed a route
half a metre under its level at a ramp and met the ramp with a leg (r4491,
r4496). What follows describes the budget of a vehicle that has no route.

The budget is short of the edges an update meets, and what it does not reach
is owed, not refused (specification K96, roadmap item 43 point 3; the finding
is naipi11's). Until 2026-11-29 an edge whose straight sweep had failed was
cached blocked whether its detours had been tried and refused or the budget
had ended before them, and stayed so until an occupied cell left the map: in
an Urban flight the budget ended in 594 updates of 611 and 372749 edges were
left so (r2918; 222337 on the stereo set, r2944). Three things answer it.
An edge to a node the body cannot occupy anywhere in its cell is blocked from
the node's placement, before the sweep and without a fan: no detour ends
anywhere else. A waypoint the body cannot occupy is refused by one point's
validation in place of a probe's two sweeps, and a fan's point validations
are charged as one probe, so a wall between two nodes that stand costs the
budget one probe, not twelve; uncharged they ran on every blocked edge a
search met with the budget spent and took a third of the feasibility
search's expansions (115 to 118 an update against 182 to 185, r4367 and
r4368 against the base's flights). And an edge the budget still does not reach is marked
beside its state (a bit an edge, allocated with the first such edge) and gets
its detours later: when a search asks the edge again with a budget in hand,
which spends the probes where the searches look, or from what the update left
of its budget when it ends, in the lattice's order from where the last update
stopped, which serves a world that stands still. A vehicle shut in a
component its searches closed (no route held and the component closed for
eight updates on end, the measure the escape's fallbacks use) gives the pass
its update's time to the deadline, not the budget alone: the budget keeps the
detours out of a search's time, and such an update has no better use of its
own. A route lost for an update or two does not: held to their 60 ms, forty
such updates of one flight took its route availability under the base's
worst (r4366, 97.95 percent against 98.19). A fan that starts is
finished, the budget being asked once before it: a fan cut halfway started
over when tried again, and with the budget spent an edge costs no more than
its straight sweep, as it did. An edge a late detour opens is handed
to the D* session with both its ends (the end beyond a blocked edge usually
holds no record) and lets the feasibility search run once more on a component
it had closed. `PERSISTENT_PLANNER3D` counts it: `edges_left_to_refinement_budget`
(left by this update), `refinements_left_to_budget` (owed when it ends) and
`edges_refined_late` (opened by a later budget). On the same two flights
182271 and 101417 edges are left to a later budget, at most 17722 and 13688 are
owed at once, an owed edge waits 23 and 46 updates on average, and 7940 and
12328 edges that had stayed blocked are opened; the update's time is
unchanged (156.2 and 155.1 ms at the 95th percentile against 156.3 and
155.7). On three surveys of the stereo set, whose updates often end before
their deadline, 260495, 83868 and 59257 edges left without a probe become
28871, 7125 and 7302 left to a later budget, none of them owed when the
flight ends, and 10331, 2729 and 2789 are opened late (r4317, r4319, r4335
replayed on the change's first version, 86022646). In a flight whose updates run to their deadline the pass at the
update's end gets no time and the late detours come from the searches' own
queries; the pass's order is the lattice's, not the vehicle's (the register).

The raw sweep is the authority on every candidate, and a segment it rejects
has to reach the cache entry that admitted it. A rejected segment names the
lattice edge it stands for — a straight edge, or a refined edge through its
waypoint — and that edge is forgotten, withheld from the feasibility search on
this world, and repaired in the D* session; only a rejected departure or a
degenerate candidate restarts the feasibility search from nothing. The first
version of the refinement treated the waypoint as it treated the departure,
and a stale refined edge then restarted the search on every update: it found
the same edge in the same cache, and the same leg failed, 2,821 times over the
540 s a vehicle stood without a route in the shaft at x ≈ 54 of the Urban
world. The execution-time refinement discards its search state on a blocked
path in the same way, forgetting the edge first.

The two other consequences of the sparse lattice are addressed as before: a
vehicle in a column that carries no node leaves through a refined free
waypoint (below), and a route whose nodes land against a jamb has its vertices
slid to the middle of the passage before it is published.

## Leaving The Vehicle's Own Position

The search reaches the lattice from wherever the vehicle stands. Normally that
is one segment to the nearest admissible node, with the departure exemption for
contact evidence the body already holds. The anchor the searches are seeded
from is kept for as long as it stays admissible, whichever node is nearest at
the moment: a vehicle resting near occupied evidence sees its nearest reachable
node flip with every raw scan, and each flip beyond a lattice diagonal restarts
the feasibility search from nothing. The walk over the anchors on exhaustion
takes precedence over the preference.

A vehicle that has come to rest close to occupied evidence — beside a wall
after a blocked-route stop — can be in a position where the swept body sweeps a
jamb on every such segment. The lattice is sparse relative to the map, so the
column the vehicle sits in may carry no node at all. The planner then reports
`start_unavailable` for as long as the vehicle stays put, and nothing changes
it: this is the pocket that ended two of the four recorded Urban runs.

When no node is reachable in a single segment, the search probes a grid
`persistent_planner_departure_refinement_subdivisions` times finer than one
lattice cell around the vehicle, nearest first and bounded by
`persistent_planner_maximum_departure_refinement_probes`, for a free point it
can reach and from which a node is reachable under the ordinary raw rule. That
point becomes the route's first waypoint. It is a route through free space like
any other: the body contract validates both legs, the leg leaving the vehicle
under the departure exemption and every later leg under ordinary raw evidence.
`PRODUCTION_MPPI_ROUTE3D` reports `departure_waypoint=true` when it was needed.

The leg leaving the vehicle carries the departure exemption for contact the
body already holds, and the proprioceptive seed that grants it is the
vehicle's own pose. The request's copy of the seed was made when its raw
world was captured — a continuation earlier — while the request start is
the vehicle's pose now: the planner re-anchors the seed at the start before
it selects a departure, and reports how far the copy had lagged
(`seed_distance_m`). Over one urban flight the copy lay 0.4–2.5 m from the
start at every refusal, and a vehicle that had drifted into contact since
was refused every departure the node's own validators, seeded at the current
pose, still granted.

A refusal at the input stage — `start_unavailable`, `goal_unavailable` — runs
no search and is decided by the raw world alone. The lifecycle latches a
failed search so that an exhausted search is not repeated on the same input,
and retries it after `route_failed_search_retry_interval_s` unless the vehicle
or the objective moved; an input refusal waited out the same interval. A
vehicle that has just stopped beside evidence it met is refused a departure
while it settles, and the next scans and its own settling are what change what
the body clears: over one urban flight five such refusals held the vehicle for
1.2–1.5 s each, most of it the interval. An input refusal is therefore retried
on every newer raw world (`retry_trigger=raw_world_changed`).

A candidate the raw world refused is retried the same way. When a search runs
and the activation rejects what it produced -- the candidate's own validation,
its certification, its execution geometry -- the refusal is the world's answer
to that candidate, not the search's answer to the problem, and a newer world
is a different answer. Held to the retry interval instead, one recorded flight
stood for nine tenths of a second with no route at all, four candidates
refused in half a second and then nothing asked again while the evidence under
it changed ten times over. A search that ran and failed on its own terms --
exhausted, or converged on no route -- still waits out the interval.

The latch only decides requests that reach it, so something has to keep asking
while the vehicle has no route. The pending-route recovery is what asks, and
it stays silent while an execution owner holds the wire. A certified
stationary hold was already exempt from that rule — it pins a position but
executes no route — and a stop is the same case: it brakes to one. Left
unexempt, the stop suppressed the successor request for its whole braking
tail, the physical invalidation that produced it was latched for a single
tick, and the deferred replan it raised was consumed by the first search; a
latched failure then sat with nothing to re-evaluate it. One recorded flight
braked and rested for two and a half seconds with the planner idle, a quarter
of that run's no-route time. Both owners are now routeless owners, and the
latch decides how often a search actually runs.

The fill is armed by the closed component itself, not only by an update whose
frontier emptied: the search is not run on an unchanged world once the
component is closed, so it never exhausts again, and a vehicle in a pocket had
the search suppressed, the fill unarmed, and both fallbacks behind it waiting
on a fill that never ran. One flight stood seventeen seconds that way. A fill
that found nothing still repeats only on a changed world.

Both fallbacks wait for the component to settle -- eight consecutive updates
closed with no route held, a second or so of flight. They answer a pocket, and
a pocket lasts; an exhaustion the next scan undoes is not one, and one flight
took sixty-one of them, each sending the vehicle backwards for a block that
had already been replanned around.

Where the fill exhausts its own reach without an exit, the vehicle's trail is
what remains. Every point of it is a pose the body occupied, so the corridor
the vehicle came through admits the body whatever the map now says about the
space beside it, and the trail reaches back as far as the mission is long. Cut to the fill's
own reach instead, it ended inside the pocket it was meant to leave, and one
flight held for fifty seconds with every trail point in the same closed
component.
The retreat is offered on every update the fill is not
running, not only on the one it exhausted on: waiting for the fill to re-fill
its thousands of cells and give up again cost one flight seventeen seconds in
the pocket. It walks the trail backwards to the first point that anchors
outside the component the searches closed, and hands that chain to the departure exactly
as the fill's own exit is handed: the legs are validated against the current
world by the departure body, so a corridor that has genuinely closed yields
nothing. Three recorded flights stood in such a pocket -- in three different
places on the same map -- for the whole of their remaining minutes, the fill
exhausting on nine updates in ten and finding an exit on three of seventeen
hundred.

When every search a start can run has run out -- the frontier emptied without
reaching the goal and marked its component closed, so it will not run again
until the world changes, and the escape fill exhausted its own reach without
an exit -- the planner publishes the route to the closest label the frontier
reached instead of nothing (`feasibility_closest_approach_published`). A
stationary vehicle in a mapped pocket changes nothing it can see, and one
recorded flight stood in one for the whole of its remaining four minutes with
every stage idle and the mission unfinished. Flying to the closest label is
what puts unmapped space in front of the sensor, and the evidence that comes
back is what reopens the search. The route is offered only when it closes at
least one lattice step of real distance on the goal, so it cannot become a
hover in place, and only after the escape fill has given up: while the fill
still has an exit to look for, the exit is the better answer.

The departure envelope decides which anchors a vehicle may leave through, and
only where it admits none at all does the hull decide instead
(`departure_hull=true` in `PRODUCTION_MPPI_ROUTE3D`). A vehicle leaves a tight
spot at hover and upright, so the envelope that contains the hull at every
tilt is not what decides whether it may leave; a vehicle resting beside
evidence its own stop had just met was otherwise refused every departure with
`start_unavailable` for a second or more at a time. Judging every departure by
the hull was tried and withdrawn: ordinary routes then left the vehicle closer
to evidence than the envelope admits, and the flights that followed were worse
on every count, one of them lost to a collision.

Selecting the connection fixes the body every departure leg answers to for the
rest of that update. Judged separately, the fallback found a departure that the
candidate validation then refused on the same leg, and the search spent whole
updates on candidates nothing could publish while the vehicle waited without a
route.

## Leaving A Closed Component

A vehicle can stand where every lattice node it reaches belongs to a component
the goal is not in. The lattice is sparse relative to the map: a 2.4 m
corridor carries no valid node unless its centre happens to fall on the grid,
and once its walls are fully observed the nodes inside it vanish from the
graph. A vehicle that entered the corridor on a route the graph still had —
while the walls were partly unobserved — then stands in a region the graph has
no way out of. Both lattice searches exhaust it: the feasibility search
empties its frontier, restarts from the same anchor and empties it again, and
D* holds no route. Two recorded Urban runs ended this way in the shaft at
x ≈ 54–61, the vehicle holding for 540 s and 640 s with the planner reporting
`feasibility_exhausted=false` throughout, because the restart cleared the
flag it had just set.

The exhaustion is now reported for the update it happened in, whatever the
search did afterwards, and the nodes the frontier had labelled are remembered
as the closed component for as long as the vehicle stays put. The anchor walk
advances on it past every anchor inside the closed component, and while every
reachable anchor lies inside it the search is not run again on an unchanged
world — every anchor of a vehicle in a closed pocket is in that pocket, and
re-exploring it from each in turn spent whole updates learning nothing. A
changed world runs it again. The escape search runs on the next updates: a flood fill
over a grid `persistent_planner_departure_refinement_subdivisions` times finer
than the lattice, within `persistent_planner_escape_search_radius_cells` of the
vehicle, through steps validated by the ordinary raw rule (the first under the
departure exemption), until it reaches a point from which a lattice node
outside the closed component is reachable. The chain of fine steps becomes the
departure: the route leaves the vehicle through every point of it and joins
the lattice at that node, so the body contract is unchanged — every leg is a
raw-validated segment — and the searches are re-seeded from the node outside.
The vehicle flies the chain and the planner trims it as each point is passed.
`persistent_planner_escape_search_maximum_probes_per_update` bounds the sweeps
one update spends on the fill while the lattice searches still run; once their
component is closed and they are not run on an unchanged world, the fill is
the only search that can hand the vehicle a way out, and it takes the
feasibility search's share of the update instead; the probe cap is sized so
that the share, not the cap, is what bounds it.
It resumes on the next update, keeps its cells across an exit that leads into
a component the searches exhaust in turn, and a fill that found nothing is
repeated only when the world changed. `PERSISTENT_PLANNER3D`
reports `escape_attempted`, `escape_found`, `escape_active`, `escape_exhausted`,
`escape_probes` and `escape_cells`; `departure_waypoints` counts the chain.

A route search serves a consumer session: the first update of a session
delivers the search's incumbent, later updates only improvements. A vehicle
that lost its route — its execution revoked after a certified stop, its
pending route retired with the execution base — holds nothing of the search
any more, and the fresh request it raises for a route is displaced by, or
held behind, the continuation of the search that is already running for the
same base. That continuation therefore opens a new consumer session whenever
the vehicle holds neither a resident nor a pending route, and the planner
delivers its incumbent again on the next update. Before this, a continuation
that kept its session answered with improvements only, and one recorded run
held for five seconds after every stop until the refinement happened to find
one.

The goal end of the search has the same weakness in a smaller form. The
search ends at a lattice node within the connector radius of the goal whose
straight connector to the goal validates. A goal set a hand's breadth above a
floor the lidar only sees late — or beside a wall a fresh scan has just put
into the memory — loses every such node at once, and a planner with no goal
anchor ran no search at all: one recorded run held for the rest of its
mission with the planner reporting `goal_unavailable` on every update, the
vehicle at rest and nothing left to observe the evidence away. The goal
connection now probes the same fine grid around the goal, within
`persistent_planner_goal_tolerance_m`, for the nearest free point a node
reaches, and the searches end there; the route still counts as reaching the
mission goal, which the mission captures within that tolerance.
`PERSISTENT_PLANNER3D` reports `goal_refined`.

The choice was between this and validating the way out with the physical
body (0.55 m) instead of the envelope (0.82 m). The vehicle entered the region
on the envelope, so a way out on the envelope exists with high probability and
is simply not expressible on the lattice; the fill finds it without touching
the safety contract, whereas a body-radius exit would have to be accepted by
the executor as well, which validates on the envelope.

The escape fill is anchored on the vehicle, and it is re-anchored -- started
over from where the vehicle now stands -- only once the vehicle has moved a
lattice step (`persistent_planner_minimum_horizontal_step_m`), the same
distance the closed component it fills out of is kept for. The fill's cells
are absolute points and the chain an exit yields is validated from wherever the
vehicle stands when it is used, so a vehicle hovering through a fraction of a
step of drift keeps the fill it has. Re-anchored at one fine step of the
departure refinement instead, the fill started over on nearly every update
while the vehicle drifted through half a metre under the local hold, never
reached its own radius and never exhausted; one recorded flight stood in a
pocket for two and a half minutes with the exit a body's width away, its
successor search in flight the whole time.

## Liveness And Safety

The liveness monitor measures progress the vehicle actually made over an
observation window. Progress is the larger of the route-station gain and the
displacement projected on the route tangent held when the window opened: a
route replaced under a moving vehicle restarts its station from a new geometry,
and the ground covered along the route it was following is progress the station
coordinate alone misses. A route generation change restarts the window, because
the two stations are not comparable.

Ground covered without route progress above
`liveness_minimum_offroute_displacement_m` is movement: a lateral or vertical
manoeuvre around an obstacle is flying, and replacing its optimised sequence
with a route connector would cut the manoeuvre short. Loops in place stay below
it, so a collapsed sampler oscillating on the spot is still recovered. A stall
must show in `liveness_stalled_windows_before_reseed` consecutive windows before
a reseed is requested.

Recovery may reseed MPPI, request strategic suffix repair, or publish a typed
hold while persistent search continues. It cannot manufacture direct goal motion
or revive an expired horizon.

Every retained or rebuilt continuation is validated from the measured state
against current raw occupied evidence and the physical swept footprint. Low
clearance by itself does not prohibit motion. If neither a nominal continuation
nor its certified fallback remains executable, `no_executable_horizon` or
`no_executable_route` hold owns execution until a new atomic plan is admitted.

## Removed Protocols

The following concepts are not part of production runtime:

- 2D or 3D risk-aware lattice route producers;
- online incremental topology, semantic frontier, and strategic lattice adapters;
- plan-level route-strategy arbitration;
- partial A* repair and parallel repair races;
- unsafe truncation generations or fingerprints;
- moving/after-hold successor negotiation;
- path-id ACK/coalescing lifecycle;
- launch-departure route-purpose dispatch.
