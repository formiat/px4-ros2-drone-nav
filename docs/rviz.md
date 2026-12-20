# RViz Visualization

RViz is a diagnostic view. Its topics do not participate in planning or
offboard control.

## Starting RViz

GUI runs enable RViz by default through the simulation wrapper. The launch
argument is `enable_rviz`. `ENABLE_RVIZ_FOLLOW_CAMERA=false` selects the
top-down configuration instead of the `drone_follow` view.

## Frames

- `map`: planner and mission frame.
- `gazebo_map`: Gazebo-aligned visualization frame, the SDF frame of the
  simulated world.
- `drone_follow`: visualization-only moving target published by offboard.
- `recording_follow`: only in a rendered recording, `drone_follow` turned
  about the vertical to where the Gazebo window's camera looks
  (`scripts/recording_view_relay.py`); no node of the stack publishes or
  reads it.

The launch derives the `gazebo_map -> map` transform from the world's
`map_to_sdf`. A world whose map frame equals the SDF frame, such as Urban
Circuit, gets the identity transform and every overlay renders map coordinates
verbatim. A world that exchanges its map axes in the SDF frame is a reflection
with no rigid-transform equivalent, so it gets a rotation that exchanges X/Y
and flips Z; map-frame overlays then negate Z and `gazebo_map`-frame overlays
exchange X/Y to compensate. All RViz publishers receive
the same `gazebo_aligned_rviz_axes_swapped` parameter, so a mirrored picture
means the parameter and the transform disagree, not a planner coordinate error.

## Current Layers

| Display | Topic |
|---|---|
| Static City Map Points | `/drone_city_nav/static_map_points` |
| Selected MPPI Horizon | `/drone_city_nav/mppi/path` |
| Selected MPPI Markers | `/drone_city_nav/mppi/markers` |
| Vehicle Directions | `/drone_city_nav/vehicle_directions` |
| Drone | `/drone_city_nav/drone_marker` |
| Evaluation Overlay | `/evaluation/markers_follow` (the following view), `/evaluation/markers_top` (the top-down view) |
| Current 3D Lidar Returns | `/drone_city_nav/current_lidar_returns_3d` |
| Raw Lidar Returns 3D | `/drone_city_nav/raw_lidar_hit_points_3d` |
| Remembered Lidar Hits | `/drone_city_nav/remembered_lidar_points` |
| Raw Memory Cells | `/drone_city_nav/raw_memory_obstacle_points` |
| Accumulated 3D Obstacle Memory | `/drone_city_nav/raw_memory_obstacle_points_3d` (the surfaces, pink) |
| Observed Darkness Or Smoke | `/drone_city_nav/raw_memory_darkness_points_3d` (occupied without a measured hit, grey: the dark the camera looked into, K14, and the smoke the ring or the lidar returned from, K37, K38; in the ordinary flight, whose light works, the grey is smoke) |
| Raw Occupied Cells | `/drone_city_nav/raw_occupied_cells` |

In the cooperative traffic mission, the lightweight planner paths are also
shown from `/vehicles/civilian_0/mppi/path` through
`/vehicles/civilian_2/mppi/path`, each with a stable color. The global MPPI,
memory, and lidar topics above represent only the vehicle selected by
`/drone_city_nav/spectator_target`. The diagnostics mux clears old marker and
point-cloud state before switching those topics. Optional displays for each
vehicle's complete memory point cloud are present but disabled by default, so
they create no RViz subscription or rendering load until enabled. The
`next_living` reselection policy moves the follow frame and the selected topics
to the next vehicle in scenario order after a typed destruction event.

## Evaluation Overlay

What the vehicle decided, where it believes it is against where it truly is,
and what its light does, drawn by `scripts/evaluation_overlay.py` whenever
RViz is open (specification K26). An evaluation component: it reads the
stack's own events (`/drone_city_nav/mission_events`), the navigation's
readiness and the offboard control mode, and what the evaluation
knows (the Gazebo pose, the carried light's share); nothing of the stack
reads `/evaluation`.

- **The state in words** in the top left corner of the view (RViz has no
  screen-fixed text: the words are placed in the world where the view's
  camera, orbiting the vehicle at its fixed yaw, pitch and distance, sees
  them there, one marker set for each of the two views): `ON THE PAD`, `TAKEOFF`, `TO
  GOAL`, `GOAL REACHED`; amber when the goal is given up, `LIGHT UNRELIABLE
  -> HOME`, `BATTERY -> HOME`, `GOAL UNREACHABLE -> HOME`; red when the sight
  is gone, `DEAD RECKONING` and `LEVEL DESCENT` (the velocity mode the
  offboard asks of the autopilot, which is the blind descent's alone); grey
  `LANDED`; red `CRASH`.
- **The light's line** under it: `LIGHT`, a ten-step bar of the share of the
  nominal intensity the injector set (the harness's knowledge), beside
  `SEES`, the share of its configured range the vehicle's latest frame alone
  grants (`sensor_frame_share` of `/drone_city_nav/mppi/navigation_progress`,
  the braking contract's reading of the frame, which the light is judged by,
  K12): the viewer sees the light fall and the vehicle see it fall. In the
  dark it reads 4 %, not the 31 % the measured range would give, which has a
  floor at the contract's 2 m margin. In the scenarios that give the light a
  battery, a third line, `CHARGE`, in seconds. On the hybrid profile a
  fourth, `GNSS TRUSTED`, `GNSS DISTRUSTED` or `GNSS BACK`, from the
  estimator's trust events (K56; roadmap item 39): the viewer sees the
  signal lied to and let go, and taken back when it agrees again. Each line
  stands on a dark backdrop facing the camera, so that it reads over the
  memory's clouds; all are drawn in the map frame, the simulator's truth
  moved into it by the world's offset, so a held-out world's pictures hold
  together (r2789 before: the camera 233 m from the memory).
- **Two trails**, the vehicle's estimate (the drone marker the offboard
  publishes) in white and the truth in green with a green sphere where the
  vehicle really is. Where the light is lost the two part: what the trails
  show is the dead reckoning's drift, and that the vehicle was down before
  the drift carried it to a wall.

In a rendered recording (`tools/render_flight.sh`) the RViz half beside the
world turns with the vehicle, in one of two views. Every recording is drawn in
the first person (the owner's choice of 2026-12-19, below) unless the caller
says `RVIZ_VIEW=behind`, which looks from behind the vehicle as the Gazebo
window's camera does: the right half is then the left half's picture drawn
from what the vehicle knows. RViz has no view that takes a frame's whole orientation; its
third-person follower takes a frame's heading, so the render's relay
(`scripts/recording_view_relay.py`) broadcasts `recording_follow` from the
pose of the Gazebo window's camera, and the view
(`scripts/rviz_recording_view.py behind`) stands on the line that camera
stands on (7 m behind the vehicle, 3.5 m above), `RVIZ_DISTANCE_M` from the
vehicle (14 m unless the caller says otherwise). RViz's lens is some 2.7
times narrower than the Gazebo window's: at the Gazebo camera's own 7.8 m the
vehicle is that much larger than on the left, at 21 m the two halves frame
the same ground. The words above were laid in the flight for the debugging
view, whose camera does not turn; the relay publishes them locked to
`recording_follow`, at the same places of the picture, on a plane 1 m before
the view's camera, where no point of the memory stands before them. The
debugging view and a live recording (`RECORD_VIDEO=1`) keep the orbit that
does not turn.

The first-person view, the default, draws the same half as the vehicle's
camera looks: level, along the vehicle's heading, from the vehicle's place onward,
the vehicle's marker and the truth's sphere not drawn, the memory drawn as
its 0.25 m voxels (as points a wall two metres away is a sparse lattice).
RViz's lens cannot be set: the recording's half is 40 degrees wide, where
the vehicle's camera sees 120, and a view standing at the vehicle shows a
fifth of the camera's picture, enlarged (the owner on the first trial: "the
zoom is very strong"). The view therefore stands 10 m behind the vehicle on
its heading and draws nothing nearer than the vehicle (its near clip): the
picture begins at the vehicle, and 4 m ahead it is three quarters as wide as
the camera's. The eye is 0.4 m over the vehicle's place, so that the plan's
ribbons, which begin at that place, run ahead as a road does. What it is
not: the camera's own perspective (a long lens from behind draws depth
flatter, and shows the walls beside the vehicle, which the camera sees only
ahead of it), and it takes the heading alone, so it stays level when the
vehicle pitches and rolls. Its trial on r5596 (72 s, 2026-12-19) passed the
recording's check, and the owner approved it for every recording that
follows (2026-12-19).

No obstacle of the truth is drawn in RViz (the owner, 2026-10-18): the
obstacles it shows are the vehicle's own memory, the smoke among them only as
the grey cloud its ring or lidar returned from. The location's smoke zones are
drawn in the world half of a recording alone (`scripts/render_world_replay.py`,
K26), where the truth belongs.

## MPPI Markers

The marker array includes:

- selected local horizon;
- previous/nominal horizon context;
- active persistent full-3D route;
- current MPPI target;
- mission start and goal;
- risk and collision annotations.

The persistent route is immutable certified strategic geometry, while the MPPI
horizon is the short executable local trajectory. The route is rendered at its
planned Z in both world profiles. Constrained-span boundaries are currently
exposed through diagnostics rather than separate RViz markers.

## Reading Lidar Layers

- Raw lidar returns are sensor-frame observations projected into map space.
- Current 3D lidar returns contain only the latest selected-spectator scan,
  using queue depth one and zero decay.
- Accumulated 3D obstacle memory contains rate-limited occupied voxel centers
  for the selected spectator in the 3D profile.
- Remembered hits persist after the obstacle leaves the current scan.
- Raw occupied cells are the merged planner evidence.
- Static points are a downsampled visualization generated from raw
  Occupancy3D. The default four-cell stride keeps RViz responsive while the
  planner continues using the full 0.5 m map. A deterministic muted eight-color
  palette separates neighboring city blocks without connected-component or
  adjacency analysis. The translucent square rendering is visualization-only.

The static 3D cloud applies the same debug-only Z sign compensation as the
other navigation markers before the legacy `gazebo_map -> map` visualization
transform flips Z. Removing that compensation places the entire city below the
RViz ground plane even though publication and planning remain healthy.

The static cloud is published once with transient-local durability. Both RViz
profiles request the same durability so a display started after the world
visualization node still receives the retained map sample.

A point visible in one layer but absent in another can be correct because the
layers represent different lifecycle stages.

## Common Misreads

- A short blue horizon is expected; MPPI executes receding horizons.
- A distant persistent route is not the command currently sent to PX4.
- The current static city contains four physical air-passage structures. Thin
  blue lines show the generated sparse medial segments; thicker green lines show
  route-intersecting traversals used as passage evidence.
- RViz path publication can be throttled below MPPI tick rate.
- A follow-camera failure is a visualization problem unless vehicle state or
  control diagnostics are also stale.
