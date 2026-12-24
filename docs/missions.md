# Missions

A mission is work the vehicle does for somebody: it is given an order, flies
without a pilot and comes back with the result the order asked for. A
scenario ([`scenarios.md`](scenarios.md)) is a flight that tests the
navigation: its goal point is the test's, and its result is a verdict on the
stack. Until roadmap item 34 every flight of this repository was a scenario:
the flight to a point, the return home, the failures on the way, the smoke,
the bodies that walk. They prove what a mission stands on (the vehicle does
not crash, R1; it arrives, R2), and none of them leaves anything behind but a
verdict.

The survey is the first mission (the owner, 2026-11-17). A patrol and the
inspection of an object followed on the same core (2026-12-09), both ordered
in flight by an operator through the flight supervisor's interface
([`supervisor_interface.md`](supervisor_interface.md)). The missions to come
(a search by heat, the following of a target, a relay) are roadmap item 47.

## The Survey Of A Location

**The order.** A volume: a box in the map frame, the part of a building, a
cave or a tunnel system somebody wants a map of (`survey_volume_m` of the
mission's file, for example
`drone_city_nav/config/urban_circuit_practice_01_survey_scenario.json`).
Nothing else: no goal point, no map of the place, no satellite signal. The
vehicle knows no location (the same code flew the three worlds below with
nothing adapted).

**The flight.** The vehicle takes off and flies to the frontiers of its own
map, the boundary between the free space it has seen and the unknown inside
the volume; it looks at each from a place it can reach, and chooses the next
(specification F20 and K59; how the layer works is
[`navigation_pipeline.md`](navigation_pipeline.md), section 9). When no
frontier is left that leads into the volume, it comes home along its own
track, lands and disarms. It comes home earlier when the battery's time left
falls under 1.1 times the way home (K32); the map is then of what it saw.
The mission chooses goals for the one planner and adds no law of its own: in
transit nothing prefers the unknown, a prohibition comes from a measurement
only, and every contact is a crash, as in every flight.

**The result.** The map. The vehicle's obstacle memory at the end of the
flight is persisted as the place's static map (`tools/survey_map.py`, K67):
the occupied cells at 0.25 m in the stack's own format, the cells the
vehicle observed, and a manifest (the place and its geometry, the run and
the commit, the frame, the resolution, the volume, the coverage). In the
simulator, where the truth is known, `tools/survey_map_check.py` reads the
map against it: coverage, alignment, displaced surfaces, and cells the map
calls flyable that are not.

**What the map is for.** The next flight in the same place starts with it as
the first content of its memory (`MEMORY_PRIOR_OCCUPANCY_3D_PATH`, K71): the
route is planned through what the survey saw from the first second, and what
the flight sees still decides wherever the two differ. The record of the
flight opens in a viewer without the stack (`tools/view_flight.sh`).

**Done** (R9) when the map covers at least 0.95 of the truth's flyable cells
of the volume that the body reaches, with no contact, the vehicle home within
the capture radius, landed and disarmed. The mean speed is a figure of a
survey, not a requirement.

**Measured** (2026-11-10, commit 00d1e1c6, each flight one that counts; the
whole record is roadmap item 11's):

| Place, volume | Sensors | Flights | Coverage | Flown, m | Home and landed | Contact |
|---|---|---|---|---|---|---|
| Urban, the start's building and the west corridor (52 x 46 x 16 m) | cameras | 3 | 0.998 to 0.999 | 600 to 1156 | 3 of 3 | none |
| the same | 3D lidar | 3 | 1.00 | 611 to 695 | 3 of 3 | none |
| Finals, the staging area (30 x 60 x 12 m) | 3D lidar | 2 | 0.994, 1.00 | 948, 1446 | 2 of 2 | none |
| Cave, the start cavern (30 x 60 x 12 m) | 3D lidar | 2 | 1.00 | 1420, 2161 | 2 of 2 | none |

Six maps made from those flights passed their check with no cell called
flyable by the flown path that the truth holds occupied; the lidar's are
aligned with the truth to 0.00 to 0.25 m at the median, the cameras' to
0.25 m. Six flights to a goal inside the Urban volume started from a map,
none with a contact.

**To fly it in the simulator:**

```bash
./scripts/sim_urban_survey_headless.sh          # the camera set; _gui.sh shows it
./scripts/sim_urban_survey_lidar_headless.sh    # the 3D lidar
python3 tools/survey_map.py rNNNN --out log/tools/maps/urban --truth log/tools/truth25/urban_r025.occupancy3d
MEMORY_PRIOR_OCCUPANCY_3D_PATH=log/tools/maps/urban/occupancy.occupancy3d \
  ./scripts/sim_urban_point_to_point_in_volume_headless.sh
```

The finals world's and the cave's surveys are `./scripts/sim_finals_survey_*`
and `./scripts/sim_cave_survey_*`; the terminal shows `SURVEY   GOAL N`, then
`SURVEY DONE -> HOME`, `SURVEY COMPLETE`, `LANDED`.

**What the mission does not do yet:**

- It has flown in the simulator only; no real vehicle has flown it.
- The order is a file read at the start. There is no ground station and no
  link to an operator: the volume cannot be given or changed in flight, and
  the map is read after the landing (roadmap item 47).
- A volume the size of a building is held; a whole district is not (345 x
  525 x 40 m was refused by the reading's budget: the technical debt).
- One vehicle. A survey divided between several is roadmap items 15 and 48.
- The map is proven against the simulator's truth and by flights that also
  see. A flight that trusts the map alone, its sensors off, has not been
  flown (roadmap item 54).
- A grating the lidar sees through and a way to a vantage round the outside
  of a building are known weaknesses (the technical debt's rows on the
  survey).
- On the development host the camera set surveys at half of real time.

## The Patrol

Not flown since 2026-12-23 (the owner's decision: a patrol is an ordinary
flight to a point, repeated). The mode, its unit tests and the record below
stand; no series, fix or release flies one.

**The order.** A route: points in the map frame, a number of laps (nought:
until told otherwise) and a period between the starts of laps on the
vehicle's clock (nought: one lap after another). The operator gives it in
flight: the station sends the route's points and then the patrol
([`supervisor_interface.md`](supervisor_interface.md)), and the supervisor
passes the stack `patrol LAPS PERIOD X Y Z ...` on the operator's channel
(K31).

**The flight.** The mission monitor flies the route one goal at a time, as
it flies an operator's goal: a point is acknowledged with the vehicle inside
the capture radius and held until the next is given; a lap begins when the
last one's period has passed; after the last lap the monitor reports the
result and the vehicle lands and disarms (specification F24, K30). The
planner sees one goal at a time and knows no patrol. Nothing is remembered
between laps but the obstacle memory, which is one for the flight: the
second lap is planned through what the first measured. The first lap can
start from an earlier flight's map, as any flight can
(`MEMORY_PRIOR_OCCUPANCY_3D_PATH`, K71). Any other
command of the operator ends the patrol; the battery and the light turn it
home as they turn any mission.

**The result.** The flight's record; `tools/patrol_laps.py` reads it lap by
lap: the time, the true path and the mean speed, each goal by the truth, the
estimate's error at each lap's end, the seconds the vehicle stood and the
seconds its controller had nothing to execute.

**Done** (R10) when every point of every lap is acknowledged within the
capture radius by the truth, the estimate's error at a lap's end grows by no
more than 0.5 m from lap to lap, no later lap is under the first lap's mean
speed by more than 3 percent nor under the set's floor, a first lap from a
map is not slower than the first lap without it (an excursion through unseen
space that the planner gave up left out), with no contact, landed and
disarmed after the last lap. The measure of the laps is the owner's of
2026-12-18; until then it read "not under the first lap's".

**Measured** (2026-12-09, commit 76d0992a; Urban, three laps between the
point-to-point scenario's start and its goal, 62 m apart in a straight line,
a lap 660 to 1170 m by the way flown; each flight one that counts):

| Sensors | The memory's first content | Flight | Mean speed of laps 1, 2, 3, m/s | Worst goal by the truth, m | Estimate's error at the laps' ends, m | Landed | Contact |
|---|---|---|---|---|---|---|---|
| 3D lidar | nothing | r5026 | 1.724, 1.968, 1.835 | 1.59 | 0.02, 0.05, 0.07 | yes | none |
| cameras | nothing | r5027 | 1.354, 1.290, 1.458 | 0.67 | 0.09, 0.10, 0.04 | yes | none |
| 3D lidar | r5026's map | r5028 | 2.444, 2.419, 2.282 | 0.67 | 0.08, 0.07, 0.05 | yes | none |
| cameras | r5027's map | r5029 | 1.387, 1.419, 1.407 | 1.26 | 0.06, 0.07, 0.02 | yes | none |

One criterion is not met in two of the four: a later lap under the first.
r5027's second lap read 4.7 percent slower, though it closed the route 27
percent sooner: its return waited 27.1 s at the goal for a first route, and
its first lap flew a route 43 percent longer. r5028's second and third read
1.0 and 6.6 percent slower: the third stood 22.0 s under 0.3 m/s on its way
back against 8.0 s in the first (holds with no route beside surfaces), and
the second differs by the route's own variation from lap to lap, with no
wait and no stop added. The patrol sends the same two goals every lap; the
wait and the holds are the planner's and stand in the technical debt.

**Measured again** (2026-12-12, commit ec3fc4bf: the wait for a first route
repaired, specification K115; the same route and command; eight flights
that count; `tools/patrol_laps.py`, `tools/route_waits.py`):

| Sensors | The memory's first content | Flight | Mean speed of laps 1, 2, 3, m/s | Stood in laps 1, 2, 3, s | Nothing to execute in laps 1, 2, 3, s | Longest wait for a lap's first route, s | Worst goal by the truth, m | Estimate's error at the laps' ends, m |
|---|---|---|---|---|---|---|---|---|
| 3D lidar | nothing | r5157 | 2.150, 2.193, 2.106 | 15.8, 34.1, 37.1 | 7.1, 4.5, 8.1 | 2.8 | 0.83 | 0.05, 0.05, 0.05 |
| cameras | nothing | r5160 | 1.416, 1.450, 1.433 | 46.5, 20.2, 17.7 | 12.7, 8.6, 11.5 | 0.7 | 1.07 | 0.14, 0.14, 0.06 |
| 3D lidar | r5157's map | r5161 | 2.083, 2.368, 2.300 | 22.4, 28.5, 24.4 | 6.7, 6.8, 10.5 | 8.7 | 0.63 | 0.09, 0.03, 0.07 |
| cameras | r5160's map | r5162 | 1.459, 1.490, 1.531 | 19.7, 12.6, 14.1 | 9.9, 7.0, 5.2 | 4.0 | 1.05 | 0.19, 0.09, 0.10 |
| 3D lidar | r5157's map | r5163 | 2.034, 2.171, 2.200 | 33.1, 34.1, 32.6 | 8.1, 2.6, 6.1 | 8.5 | 0.60 | 0.09, 0.03, 0.06 |
| 3D lidar | r5157's map | r5164 | 2.281, 2.101, 2.393 | 32.1, 38.2, 16.2 | 7.2, 14.9, 7.7 | 7.6 | 0.64 | 0.06, 0.05, 0.10 |
| cameras | nothing | r5165 | 1.427, 1.503, 1.508 | 34.4, 21.7, 15.2 | 7.0, 8.3, 8.0 | 1.7 | 1.41 | 0.15, 0.05, 0.13 |
| cameras | nothing | r5168 | 1.400, 1.485, 1.359 | 50.1, 17.2, 37.9 | 13.9, 9.9, 22.3 | 1.2 | 0.82 | 0.34, 0.05, 0.34 |

Every flight landed and disarmed with no contact. No lap waits for a route
any more (36.9 to 138.5 s in three flights of 2026-12-11). Three later laps
of sixteen still read under their first: r5157's third by 2.0 percent,
r5164's second by 7.9 and r5168's third by 2.9. Each is the vehicle
standing where its route was revoked beside a surface, the holds of the
technical debt; a lap's mean speed scatters by as much on one way under one
code (r5164's three laps flew 2.281, 2.101 and 2.393 m/s). A first lap from a map
is flown on the known way: r5161's closed the route in 313.0 s against the
373.5 s of r5157's first lap without a map, over 652 m against 803 m, and
reads 3.1 percent slower by the mean speed. The first objective of a flight
from a map, given before the patrol, waits 40 s for its route on the lidar
and 11 s on the cameras (the technical debt).

**Measured a third time** (2026-12-13, commit 968b9a05: on the lidar the
published estimate's frame held to where the obstacle memory was laid,
specification K116, and the meeting of the planner's searches bounded, K115;
the same route and command; eight flights that count, each at its first
attempt; `tools/patrol_laps.py`, `tools/route_waits.py`):

| Sensors | The memory's first content | Flight | Mean speed of laps 1, 2, 3, m/s | Stood in laps 1, 2, 3, s | Nothing to execute in laps 1, 2, 3, s | Longest wait for a lap's first route, s | Worst goal by the truth, m | Estimate's error at the laps' ends, m |
|---|---|---|---|---|---|---|---|---|
| 3D lidar | nothing | r5181 | 2.150, 2.150, 2.196 | 34.7, 19.9, 33.6 | 15.2, 9.4, 12.5 | 12.0 | 0.54 | 0.08, 0.04, 0.05 |
| cameras | nothing | r5183 | 1.445, 1.474, 1.505 | 20.2, 19.7, 11.1 | 6.0, 8.0, 7.1 | 1.7 | 0.74 | 0.36, 0.33, 0.06 |
| 3D lidar | r5181's map | r5184 | 2.208, 2.273, 2.245 | 24.0, 23.0, 23.9 | 11.1, 12.4, 14.8 | 4.9 | 0.63 | 0.07, 0.02, 0.07 |
| 3D lidar | r5181's map | r5185 | 2.204, 2.337, 2.234 | 23.5, 23.9, 24.4 | 6.3, 2.8, 8.2 | 2.4 | 0.58 | 0.08, 0.09, 0.07 |
| 3D lidar | r5181's map | r5186 | 2.180, 2.351, 2.182 | 30.9, 25.4, 27.5 | 7.0, 8.9, 6.7 | 2.9 | 0.58 | 0.04, 0.07, 0.04 |
| cameras | r5183's map | r5187 | 1.441, 1.478, 1.495 | 26.3, 10.6, 16.7 | 10.3, 11.3, 8.2 | 1.2 | 1.09 | 0.54, 0.13, 0.09 |
| cameras | nothing | r5188 | 1.409, 1.470, 1.544 | 31.9, 24.8, 13.6 | 9.0, 11.9, 8.2 | 0.9 | 0.97 | 0.15, 0.08, 0.04 |
| cameras | nothing | r5189 | 1.387, 1.479, 1.483 | 30.4, 18.7, 21.2 | 10.4, 8.2, 7.8 | 1.1 | 1.50 | 0.49, 0.35, 0.14 |

Every flight landed and disarmed with no contact, and no later lap of the
sixteen reads under its first. The nearest are r5181's second (2.15010
against 2.15007 m/s) and r5186's third. On the lidar a later lap is now
published where the first lap laid the place (0.04 to 0.07 m from it at the
median against 0.06 to 0.29 m, `tools/lap_shift.py`), and the memory holds
its walls once. On the cameras the same rule was flown twice and taken off:
it doubled the estimate's error against the truth and laid the laps no
nearer (K116); the cameras' laps rest on the scatter of a lap's mean speed.
The first lap from a map: r5184's closed the route in 310.7 s against the
397.0 s of r5181's and reads 2.208 against 2.150 m/s; r5187's in 474.5 s
against the 678.0 s of r5183's, over 684 m against 979 m, and reads 1.441
against 1.445 m/s. The first objective of a flight from a map waits 28 s on
the lidar and 16 s on the cameras (the technical debt).

**Measured a fourth time** (2026-12-17 and 18; the lidar on 41f7823d, the
cameras on eaf437f4, after the repairs K123 to K126 that these flights'
own contacts and stands asked for; the same route and command; eight
flights that count):

| Sensors | The memory's first content | Flight | Mean speed of laps 1, 2, 3, m/s | Stood in laps 1, 2, 3, s | Nothing to execute in laps 1, 2, 3, s | Longest wait for a lap's first route, s | Worst goal by the truth, m | The estimate at the ends of laps 1, 2, 3, m |
|---|---|---|---|---|---|---|---|---|
| 3D lidar | nothing | r5453 | 2.301, 2.323, 2.359 | 22.4, 15.8, 23.4 | 10.3, 12.5, 4.9 | 5.5 | 0.84 | 0.02, 0.05, 0.03 |
| 3D lidar | r5181's map | r5450 | 2.186, 2.124, 2.491 | 30.0, 39.7, 19.8 | 12.9, 8.7, 6.5 | 6.6 | 0.88 | 0.03, 0.06, 0.05 |
| 3D lidar | r5181's map | r5451 | 2.226, 2.466, 2.321 | 20.9, 16.8, 24.0 | 6.3, 10.1, 7.7 | 5.4 | 0.62 | 0.03, 0.04, 0.06 |
| 3D lidar | r5181's map | r5452 | 2.051, 2.165, 2.266 | 32.1, 29.5, 17.3 | 6.1, 6.2, 6.0 | 3.3 | 0.77 | 0.05, 0.06, 0.06 |
| cameras | nothing | r5525 | 1.430, 1.447, 1.491 | 18.2, 26.3, 17.7 | 9.2, 9.8, 5.7 | 1.3 | 0.79 | 0.26, 0.03, 0.06 |
| cameras | r5183's map | r5526 | 1.489, 1.474, 1.503 | 17.2, 23.8, 18.2 | 6.0, 5.7, 9.1 | 4.2 | 0.78 | 0.09, 0.07, 0.06 |
| cameras | nothing | r5534 | 1.420, 1.546, 1.458 | 30.8, 12.1, 20.8 | 11.0, 6.6, 8.0 | 1.3 | 1.16 | 0.19, 0.04, 0.11 |
| cameras | nothing | r5535 | 1.313, 1.542, 1.508 | 50.1, 12.7, 11.1 | 14.3, 5.7, 4.0 | 1.1 | 0.89 | 0.21, 0.19, 0.08 |
| 3D lidar | r5453's map | r5542 | 2.198, 2.149, 2.220 | 26.5, 24.5, 29.1 | 14.2, 4.7, 6.8 | 6.6 | 0.59 | 0.06, 0.02, 0.03 |
| cameras | r5525's map | r5543 | 1.413, 1.500, 1.512 | 27.3, 15.6, 17.7 | 9.8, 11.5, 6.6 | 1.5 | 0.81 | 0.22, 0.07, 0.11 |

Every flight landed and disarmed with no contact. Two later laps of the
sixteen read under their first, r5450's second by 2.8 percent and r5526's
by 1.0, each on one stand more in a shaft. The first lap from a map: on the
cameras 429.0 s against 709.8, 1025.3 and 834.3 s; on the lidar 309.5,
309.8 and 340.1 s against 330.1 s, so one of the three is ten seconds the
slower, and all three read under r5453's first lap by the mean speed. The
first objective of a flight from a map still waits 28 to 29 s on the lidar
and 15 s on the cameras.
The last two rows are the flights from the maps of this measurement's own
first flights (r5453, r5525), as the patrol's acceptance defines its group;
the four above them started from the maps of 2026-12-13. Of that group of
four (r5453, r5525, r5542, r5543) the lidar's flight from the map reads its
second lap 2.2 percent under its first and its first lap 16.8 s longer than
r5453's; the other three meet every condition.

By the measure the owner set on 2026-12-18 (specification R10: a later lap
not under its first by more than 3 percent, and the first laps compared
with an excursion through unseen space left out) the group of four meets
the patrol's conditions: r5542's second lap is 2.2 percent under its first,
and its first lap took 308.4 s without the 38.5 s and 83.3 m it spent on a
way through unseen space that proved closed, against r5453's 330.1 s.

**Flown a fifth time** (2026-12-19, the lidar without a map on aa7bd37e,
after K127's change of the curvature law, as the flights a change of that
law owes; the same route and command; three flights that count):

| Sensors | The memory's first content | Flight | Mean speed of laps 1, 2, 3, m/s | Stood in laps 1, 2, 3, s | Nothing to execute in laps 1, 2, 3, s | Longest wait for a lap's first route, s | Worst goal by the truth, m | The estimate at the ends of laps 1, 2, 3, m |
|---|---|---|---|---|---|---|---|---|
| 3D lidar | nothing | r5547 | 2.313, 2.369, 2.291 | 23.0, 15.8, 16.8 | 6.3, 5.6, 10.6 | 6.6 | 0.62 | 0.04, 0.06, 0.06 |
| 3D lidar | nothing | r5548 | 2.216, 2.338, 2.231 | 45.3, 27.5, 28.0 | 14.9, 11.5, 6.2 | 18.4 | 0.85 | 0.04, 0.06, 0.04 |
| 3D lidar | nothing | r5549 | 2.302, 1.985, 2.118 | 28.5, 53.9, 33.0 | 5.5, 9.8, 10.0 | 7.0 | 0.40 | 0.05, 0.02, 0.06 |

Every flight landed and disarmed with no contact. Two later laps of the six
read under their first by more than 3 percent, both r5549's (13.8 and 8.0
percent): its second lap stood 18 s in the throat of the shaft at (58, -25,
5), where r5453 stood 4 s and r5542 ten (the technical debt's row on the
holds at surfaces). By R10's measure these three flights do not meet the
condition on the laps; the group of four above did.

**To fly it in the simulator** (the scripted station's steps: the link at
40 s, the patrol at 45 s, three laps, no period, the points north, east and
down of the autopilot's origin, which is the start):

```bash
PILOT_EVENTS="station:on@40;station:patrol:3:0:2.610,62.260,-4.853:0,0,-2.0@45" \
  SMOKE_DURATION_S=4200 ./scripts/sim_urban_point_to_point_headless.sh
python3 tools/patrol_laps.py rNNNN
```

**What the patrol does not do yet:**

- It has flown in the simulator only.
- A period between the starts of laps is read from the command (tested)
  and waited for by the monitor (not flown: the flights' period was
  nought).
- The route is points; a lap is not a schedule of the day, and a dock to
  charge at between laps is roadmap item 47's.
- A standing vehicle can wait up to a minute for the first route of a leg
  (the technical debt's row on the lattice's repair).

## The Inspection Of An Object

**The order.** A box in the map frame round the object and a distance d from
its surface (1.5 m by default), given in flight:
`inspect XMIN YMIN ZMIN XMAX YMAX ZMAX D [NX NY NZ]` on the operator's
channel, through the supervisor's interface. The object is never named by a
model: the code knows no location.

**Which faces** (the owner's rules of 2026-12-18; specification F27 and
K128). Without a normal the mission looks at every face of the object. With
one, the face that looks that way: only the surface whose measured normal is
within 45 degrees of the named one is planned, so a wall given as the object
is looked at from the side the operator means and not from behind. And the
way to a viewpoint is bounded by the object's size, the perimeter in plan of
the box grown by d plus the box's height: once the first frame is taken, a
viewpoint to which the path flown since the last frame plus the planner's
route still ahead is longer than that is given up at once
(`INSPECTION_VIEWPOINT_SKIPPED ... reason=way`), and with it the surface that
faces the way it does, which is reached by the same way. The way to the
object, before the first frame, has no bound. A surface the camera cannot
have in its field from the surface's own viewpoint gets none: the camera
looks along the heading, level, so the top of a box is flown over by nobody.
And no viewpoint stands over the object or under it: where a point of the
measured surface lies within the clearance law of a viewpoint in plan, the
viewpoint is not kept (the planner's law is horizontal, and a vehicle at
rest near its goal is acknowledged where it stands: r5603).

**The flight.** The mission is the survey node's mode
(`enable_inspection_mission`; specification F25 and K110). First the vehicle
surveys the box grown by d, so that a face its sensor has not seen is looked
at and never guessed, and reads frontiers in that box alone (the survey
mission also follows the unknown outside its volume within the sensor's
reach, which round an object in a hall took the lidar set through the city
before the first pass: r5600, r5601); a survey that finds nothing to fly to from where the
vehicle is, outside that volume, flies to the volume's nearest point and
begins again there. Then the passes: the memory's measured surface inside
the box, each cell with the normal of the plane the depth points through it
make; viewpoints d out along the normals, lower by the camera's height, kept
only where nothing beside the vehicle stands nearer than d less a voxel and
nothing at all, the floor included, inside the clearance law (a viewpoint
the floor refuses is raised while its surface point stays in the frame, so
that the foot of a standing object is looked at from as low as the law
lets the vehicle stand); each flown as two goals of the one planner, an
approach point
2.5 m farther out and then the viewpoint, so that the last motion, which the
vehicle's nose follows, faces the surface. The leg is shorter than the turn
(2.5 s for half a turn at 0.8 rad/s), so the hold at the captured viewpoint
finishes it (specification K121). At rest there for a second, the heading
within 10 degrees of facing the surface, or after five seconds whatever they
are, the frame is logged
with the pose and the time (`INSPECTION_FRAME`; the pictures themselves are
the flight's record's). The distance of a frame is held by the scan itself
(specification K132): the planner rests a vehicle near a goal, a quarter
metre off it at the 95th percentile, and the memory holds a surface up to
half a metre off where it stands, so the range from the vehicle to the
object is read on the last scan's own returns (those inside the ordered box
and a voxel round it, the nearest twentieth of them at its farthest:
`range_m` of the frame's line), and a vehicle that rested with that range
more than 0.25 m under d or 0.35 m over it flies the viewpoint again, set where the range says
the distance is, from its approach (`INSPECTION_VIEWPOINT_AGAIN`), twice at
the most. After every viewpoint the passes are planned again
on the memory as it then is, leaving out what the frames taken saw from
where they were taken, so a frame taken with the nose off the surface is
taken again. When no surface is left the vehicle comes home, lands and
disarms. The mission adds no law of its own.

**The result.** The frames: the flight's log carries each with its pose, its
time, its distance from the surface and its heading's error. In the
simulator `tools/inspection_coverage.py` reads the flight against the truth:
the share of the object's surface the frames saw, the true distance at each
frame and over the whole passes, the nose's error.

**Done** (R11) when the frames cover at least 0.90 of the object's surface
by the truth that the body reaches at d (each surface voxel seen by one
frame within d plus or minus 0.5 m and 45 degrees of its normal), the true
distance at the frames is within 0.5 m of d at the 95th percentile and over
the passes never under the clearance law (0.82 m), with no contact, home,
landed and disarmed.

**Measured** (2026-12-09; Urban, one face of the start hall's north wall, 6
x 4 m between 10 and 14 m of height, d 1.5 m; each flight one that counts;
the lidar set frames with its thermal camera, 57 x 44 degrees, the stereo
set with its left camera, 120 x 105):

| Sensors | Commit | Flight | Frames | Coverage | Distance's error from d, p50 / p95, m | Least distance over the passes, m | Passes, s | Home and landed | Contact |
|---|---|---|---|---|---|---|---|---|---|
| 3D lidar | 000c4798 | r5032 | 79 | 0.961 | 0.10 / 0.30 | 0.97 | 1173 | yes | none |
| 3D lidar | 000c4798 | r5033 | 55 | 0.990 | 0.08 / 0.28 | 0.83 | 780 | yes | none |
| cameras | 145ec791 | r5036 | 19 | 0.901 | 0.12 / 0.43 | 0.96 | 334 | yes | none |
| cameras | 145ec791 | r5037 | 21 | 0.977 | 0.22 / 0.41 | 1.06 | 372 | yes | none |

The first pair on the cameras (r5034 and r5035, 000c4798) came home with no
frame: from the pad, 16 m from the box, the pair's 6.4 m reach left the
survey nothing to fly to. The entry to the volume (145ec791) repaired it;
the lidar's flights do not reach that branch.

**Round an object, and a wall by its named face** (2026-12-20; Urban; the
object a box 3 x 4 x 3 m set down in the start hall by the scenario, ordered
as that box grown by 0.5 m, with no face named; the wall the one above,
ordered with the normal of its hall side; d 1.5 m; each flight one that
counts, at its first attempt). For the object the coverage is of its four
side faces together, with the least of them; the top, which a camera level
along the heading does not frame, is told apart:

| Sensors | Commit | Flight | Order | Frames | Coverage | Least side face | Top | Distance's error from d, p50 / p95, m | Least distance over the passes, m | Passes, s | Home and landed | Contact |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3D lidar | fcb6b21f | r5607 | the object | 90 | 0.971 | 0.946 | 0.070 | 0.11 / 0.38 | 1.27 | 1192 | yes | none |
| 3D lidar | fcb6b21f | r5608 | the object | 91 | 0.961 | 0.910 | 0.012 | 0.15 / 0.41 | 1.12 | 1185 | yes | none |
| cameras | ba6128fc | r5610 | the object | 64 | 0.982 | 0.955 | 0.093 | 0.21 / 0.51 | 1.01 | 869 | yes | none |
| cameras | ba6128fc | r5611 | the object | 40 | 0.957 | 0.883 | 0.081 | 0.14 / 0.29 | 1.44 | 512 | yes | none |
| 3D lidar | fcb6b21f | r5605 | the wall, its hall side named | 50 | 1.000 | - | - | 0.11 / 0.30 | 1.07 | 590 | yes | none |
| cameras | fcb6b21f | r5606 | the wall, its hall side named | 17 | 0.995 | - | - | 0.11 / 0.21 | over 1.0 | 221 | yes | none |

No viewpoint was given up for its way or its time, and none stood on the
wall's far side. One measure is not met, by 0.01 m: the distance at the 95th
percentile in r5610 (the technical debt: the stereo memory's surface a voxel
or two beyond the truth, the vehicle at rest short of its viewpoint, the
estimate). The truth of the object is a copy of the world's grid with the box
in it (`tools/truth_with_box.py`), named to the tool by `--grid` and
`--passes-grid`.

**With the frame's distance held by the scan and the arrival bounded**
(2026-12-23; specification K132 and K134; the same object, wall and orders;
each flight one that counts, the lidar's second round the object at its
second attempt, the first refused by the host's verdict):

| Sensors | Commit | Flight | Order | Frames | Coverage | Least side face | Top | Distance's error from d, p50 / p95, m | Least distance over the passes, m | Passes, s | Home and landed | Contact |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3D lidar | 301713a3 | r5735 | the object | 93 | 0.967 | 0.901 | 0.047 | 0.09 / 0.20 | 1.12 | 1622 | yes | none |
| 3D lidar | 301713a3 | r5737 | the object | 81 | 0.967 | 0.910 | 0.035 | 0.08 / 0.21 | 1.18 | 1329 | yes | none |
| cameras | 301713a3 | r5738 | the object | 52 | 0.992 | 0.989 | 0.116 | 0.12 / 0.31 | 1.02 | 1013 | yes | none |
| cameras | 301713a3 | r5739 | the object | 52 | 0.975 | 0.946 | 0.122 | 0.10 / 0.31 | 0.97 | 918 | yes | none |
| 3D lidar | 301713a3 | r5740 | the wall, its hall side named | 50 | 1.000 | - | - | 0.09 / 0.22 | over 1.0 | 601 | yes | none |
| cameras | 301713a3 | r5741 | the wall, its hall side named | 14 | 0.992 | - | - | 0.04 / 0.18 | over 1.0 | 312 | yes | none |

Every measure is met in the six: no viewpoint given up, none on the wall's
far side (every frame of the wall taken from the hall, by the truth), the
frames within 0.31 m of d at the 95th percentile, the vehicle never nearer
the truth than 0.97 m over the passes. The series flown with the scan's
range alone (`35fdf4e1`, r5708 to r5712 and r5714) had held the frames
(0.18 to 0.30 m at the 95th percentile, the sides 0.961 to 1.000) and came
0.80 m from the object for a tenth of a second once (r5708): the leg to a
viewpoint is flown toward the surface, and the vehicle passed the viewpoint
by 0.31 m at the 95th percentile and 0.75 m at the most over 983 legs
(`tools/inspection_legs.py`). A stop is since approached no faster than the
distance left over 1.09 s (specification K134): on the lidar the advance is
0.17 m at the 95th percentile and 0.27 m at the most over the 225 legs of
r5735 and r5737. On the stereo set the truth's advance still reads 0.26 to
0.40 m at the 95th percentile: there it is the estimate's own error, which
the vehicle flies by. The price is time: a vehicle that now rests short of
a viewpoint is brought in by the scan's rule (20 to 31 repeats a flight
round the object), and the lidar's passes take 1329 and 1622 s against 1185
and 1192.

**With a cell that has no plane held at its centre and the range's trigger
by the side** (2026-12-24; specification K110 and K132; the same object,
wall and orders; each flight at its first attempt):

| Sensors | Commit | Flight | Order | Frames | Coverage | Least side face | Top | Distance's error from d, p50 / p95, m | Least distance over the passes, m | Passes, s | A frame, s | Viewpoints flown again | Home and landed | Contact |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3D lidar | e5bb74f9 | r5753 | the object | 78 | 0.971 | 0.937 | 0.012 | 0.09 / 0.25 | 0.94 | 1080 | 14.0 | 3 | yes | none |
| 3D lidar | e5bb74f9 | r5754 | the object | 78 | 0.967 | 0.910 | 0.047 | 0.10 / 0.26 | 0.94 | 1121 | 14.6 | 5 | yes | none |
| 3D lidar | e5bb74f9 | r5755 | the object | 87 | 0.967 | 0.928 | 0.076 | 0.07 / 0.22 | 1.01 | 1220 | 14.2 | 2 | yes | none |
| 3D lidar | e5bb74f9 | r5756 | the object | 90 | 0.961 | 0.910 | 0.041 | 0.09 / 0.25 | 1.02 | 1222 | 13.7 | 2 | yes | none |
| cameras | e5bb74f9 | r5757 | the object | 47 | 0.984 | 0.964 | 0.099 | 0.17 / 0.31 | 1.04 | 668 | 14.5 | 6 | yes | none |
| cameras | e5bb74f9 | r5758 | the object | 49 | 0.975 | 0.910 | 0.081 | 0.09 / 0.25 | 0.88 | 678 | 14.1 | 4 | yes | none |
| 3D lidar | e5bb74f9 | r5759 | the wall, its hall side named | 48 | 1.000 | - | - | 0.09 / 0.30 | over 1.0 | 571 | 12.1 | 0 | yes | none |
| cameras | e5bb74f9 | r5760 | the wall, its hall side named | 15 | 0.987 | - | - | 0.12 / 0.18 | over 1.0 | 208 | 14.9 | 0 | yes | none |

Every measure is met in the eight, and a frame round the object takes 13.7
to 14.6 s on the lidar and 14.1 and 14.5 s on the cameras, where it took
16.6 and 17.6, 18.0 and 19.9 s on `301713a3` and 15.7 s before the
arrival's law (`tools/inspection_repeats.py`). What stood behind the time:
a viewpoint flown again costs 12 s and a frame without one 13.0 to 13.8 s,
so the whole of it is the count of repeats, 20 to 31 a flight. Two causes,
each measured against the truth:

- **A surface cell that no plane of the mission reached** (half of a plan's
  cells) was held at its face on the open side, a voxel in front of the
  object's true face in 28 of 31 viewpoints flown again; its viewpoint
  stood that much too far. It is held at its centre now (K110), and no
  viewpoint's surface point on the lidar stands over 0.20 m outside the true
  face. That alone changed nothing (r5752 on `b4c722d4`: 26 repeats in 88
  frames, 18.1 s a frame).
- **A quarter metre "too far" by the range was mostly within the frame's
  tolerance by the truth** (14 of r5752's 21 viewpoints flown again). The
  scan's range reads the surface as far as it is or farther (the range less
  the true distance -0.04 to +0.19 m on the lidar and 0.00 to +0.24 m on the
  cameras, 5th to 95th percentile), and the vehicle rests short of a
  viewpoint as far the second time as the first (the second less the first
  -0.16 to +0.12 m, correlation 0.74), so a repeat mends where the surface
  was assumed and nothing else. The range asks for the viewpoint again a
  quarter metre too near, as before, and 0.35 m too far (K132).

The price: with its viewpoints an eighth of a metre nearer the vehicle
comes nearer the object, 0.94 to 1.02 m at the least over the lidar's passes
and 0.88 and 1.04 m over the cameras' (1.12 and 1.18, 0.97 and 1.02 m
before), the clearance law's 0.82 m kept in every flight.

**To fly it in the simulator** (the station's steps: the box's centre north,
east and down of the autopilot's origin, which is the start, its
half-extents, the distance):

```bash
INSPECTION_MISSION=true \
  PILOT_EVENTS="station:on@40;station:inspect:18.503,4.251,-4.26:0.75,3.0,2.0:1.5@45" \
  SMOKE_DURATION_S=4200 ./scripts/sim_urban_point_to_point_headless.sh
python3 tools/inspection_coverage.py log/runs/rNNNN --passes-grid=PATH
```

A face is named by its normal after the distance, north, east and down
(`...:1.5:-1,0,0@45` is the wall's hall side), and an object that the world
does not hold is set down by `SCENARIO_OBJECTS` (its corners in the map
frame; the place by `tools/object_candidates.py`):

```bash
INSPECTION_MISSION=true SCENARIO_OBJECTS="8.5,28,7.75,11.5,32,10.75" \
  PILOT_EVENTS="station:on@40;station:inspect:8.753,9.251,-1.76:2.5,2.0,1.75:1.5@45" \
  SMOKE_DURATION_S=4200 ./scripts/sim_urban_point_to_point_headless.sh
```

`--passes-grid` names a voxelization of the world at 0.0625 m, on which the
distances are read (the tool's head gives the command that makes it);
without it they are read on the 0.25 m truth, which puts this wall up to
0.19 m nearer than it stands. The lidar set flies the same with
`./scripts/sim_urban_point_to_point_lidar_headless.sh`.

**What the inspection does not do yet:**

- It has flown in the simulator only, round one box and on one face of a
  wall.
- The top of an object is not framed: the cameras of both sets look level
  along the heading, and a surface that looks up is never within 45 degrees
  of a frame's line. A camera on a gimbal, or one that looks down, would
  frame it.
- On the stereo set the frame's distance stands at the edge of its measure
  (0.29 to 0.54 m from d at the 95th percentile in the flights round the
  object): the memory lays a surface a voxel or two beyond the truth where
  it was seen askew, the vehicle rests where the planner stops it and not at
  the viewpoint, and the estimate adds its own 0.2 to 0.3 m (the technical
  debt).
- The order has to leave the memory's error room: the object grown by 0.5 m.
  Grown by one voxel, a face the stereo memory laid outside it had no
  viewpoint (r5603).
- The nose faces the surface only as well as the last motion turned it: a
  goal carries no heading. At the median a frame looks 8 to 22 degrees off
  the normal, and a frame that saw nothing is taken again (the technical
  debt).
- The frames are log lines with poses; no picture is cut out, stitched or
  sent to the operator (roadmap item 59's later stages).
- An inspection is not repeated: the frames of one flight are not the order
  of the next, and no reference picture is kept to frame by. Industrial
  products are valued for exactly that, the same frame every time, and give
  the object as this mission does, as a volume; how they do it and what it
  means here is in [related_work.md](related_work.md), "How Products Inspect
  An Object", to be read before the mission is taken further.
- The object is a box; a mast or a column has no cylinder to be given by.
- The vehicle arrives at a viewpoint as at any goal and can pass it toward
  the surface before it settles: by 0.1 m at the median and 0.8 m at the
  most in the flights, where the least true distance was 0.83 m against
  the law's 0.82 (the technical debt).
- The box takes the memory's cells by their centres: a second surface that
  the memory places inside the box is inspected too.
