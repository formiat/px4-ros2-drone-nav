# External Environment Candidates

## Scope

This document records the environment-selection and import-feasibility work that
precedes roadmap items 7, 8, and 9. It does not claim that any imported world is
already integrated into a mission or that full-mission validation is complete.

The current generated city remains the deterministic regression fixture. The
external candidates expose the planner and generalized static topology compiler
to irregular collision meshes, non-axis-aligned walls, tunnels, caverns, ramps,
and vertical shafts.

Downloaded source assets and generated candidate artifacts are stored under
`external/environment-candidates/`. The complete local working set is about
2.0 GB and is intentionally ignored by Git.

The distribution contract is committed as
`environments/environment_manifest.yaml`. It contains all three confirmed-fit
external worlds and one compact repository fixture. Candidate evaluation data
is broader than the supported distribution set.

## Selection Criteria

A primary candidate must satisfy all of the following:

- redistribution and local use are permitted by an explicit license;
- collision geometry represents the openings rather than closing them with a
  coarse bounding box;
- the world has enough metric clearance for the configured swept vehicle
  footprint;
- geometry can be resolved deterministically without silently dropping models;
- collision meshes can be converted into raw Occupancy3D without artificial
  clearance inflation;
- the resulting map has bounded dimensions and a practical ESDF representation;
- the environment exercises genuine 3D navigation rather than only a planar
  maze.

The classification below concerns suitability for environment integration and
passage-planning validation. Successful topology compilation is not evidence
that current missions can already fly through these worlds.

## Classification

| Candidate | Source revision | Classification | Reason |
|---|---:|---|---|
| Finals Prize Round World 07 | Fuel world v1 | **Confirmed fit** | Large hybrid SubT environment combining tunnel, urban, and cave geometry. Collision import, 0.5 m Occupancy3D, ESDF3D generation, and a collision-only Gazebo Harmonic server load all succeeded. This is the primary candidate. |
| Cave Circuit Practice 01 | Fuel world v2 | **Confirmed fit** | Contains elevation pieces, caverns, and multiple explicit vertical-shaft assets. Both 0.5 m and 1.0 m static maps were generated. The 0.5 m map is expensive, so this is the vertical-passage stress world rather than the default world. |
| Urban Circuit Practice 01 | Fuel world v1 | **Confirmed fit** | Multi-level rooms, corridors, bends, and elevation changes. Collision import and a compact 0.5 m static map succeeded. It is a useful secondary indoor/urban candidate. |
| Open Sky Baylands | the autopilot's `baylands.sdf` with Fuel's `baylands` v3 and `Coast Water` v3, a repository fixture | **Confirmed fit (open sky)** | Roadmap item 39, stage 0: a park by the water under the sun, 786 x 566 m, the ground at z 0 with trees and buildings to 34 m, three collision meshes of 870,602 triangles; the 0.5 m Occupancy3D 1573 x 1141 x 102 (3.7 M occupied voxels) built on 2026-10-31; the water carries no collision. The open-sky world of item 39. |
| Tunnel Circuit Practice 01 | Fuel world v1 | **Uncertain** | Import and static-map generation succeeded, but the world is mostly a wide, repetitive, near-planar tunnel network. It tests scale and mesh complexity better than arbitrary 3D passages. |
| AWS RoboMaker Hospital, three floors | commit `7161eb8448f5cba6a469da7a79ae5d660b0b7f58` | **Uncertain** | Visually realistic and multi-floor, but it is a legacy Gazebo Classic world with tight indoor clearance. Several disabled props are hidden at approximately `z=-757768997 m`; strict map generation therefore rejects the unmodified world instead of guessing which geometry to discard. A typed migration/filter policy is required. |
| Cave World | Fuel world v1 | **Rejected as primary** | The irregular cave collision mesh imports correctly, but the physical extent is only about 21 x 25 x 8.5 m. Retained locally as a compact mesh-import smoke fixture. |
| AWS RoboMaker Small Warehouse | commit `ee0af733315e78432408c3cd98d378ecee5f767c` | **Rejected as primary** | Only about 18 x 25 x 15 m and has no useful complex 3D passage. Static import is valid, so it remains a small regression candidate. |
| Industrial-Warehouse | Fuel world v4 | **Rejected as primary** | Similar small footprint and no meaningful vertical passage. One dynamic object is correctly omitted from the static map. |

The three confirmed candidates come from the Open Robotics DARPA Subterranean
Challenge environment set. Upstream describes the set as tile-based Tunnel,
Urban, and Cave worlds containing vertical pits and shafts, with larger worlds
spanning hundreds to thousands of metres:
<https://www.openrobotics.org/blog/2022/2/3/subt-part-2-robots-and-environments>.

## Static Map Evidence

All successful maps below were generated from collision geometry at 0.5 m
resolution, except the explicitly listed 1.0 m Cave variant. The ESDF uses the
existing sparse, chunked project format.

| Candidate | Grid dimensions | Dense voxel domain | Collision triangles | Occupied voxels | Occupancy3D | ESDF3D |
|---|---:|---:|---:|---:|---:|---:|
| Finals Prize Round World 07 | 892 x 843 x 136 | 102,266,016 | 2,100,372 | 747,205 | 1.1 MB | 39 MB |
| Cave Circuit Practice 01, 0.5 m | 1203 x 956 x 458 | 526,731,144 | 1,335,543 | 1,638,744 | 2.3 MB | 100 MB |
| Cave Circuit Practice 01, 1.0 m | 602 x 478 x 230 | 66,183,880 | 1,335,543 | 377,852 | 620 KB | 11 MB |
| Urban Circuit Practice 01 | 605 x 528 x 73 | 23,319,120 | 1,811,856 | 356,853 | 624 KB | 9.9 MB |
| Tunnel Circuit Practice 01 | 668 x 668 x 56 | 24,988,544 | 2,586,956 | 1,271,276 | 1.5 MB | 12 MB |
| Cave World | 42 x 50 x 17 | 35,700 | 74,353 | 1,684 | 4 KB | 24 KB |
| AWS Small Warehouse | 36 x 50 x 30 | 54,000 | 1,612 | 9,005 | 8 KB | 8 KB |
| Industrial-Warehouse | 36 x 50 x 30 | 54,000 | 920 | 6,675 | 8 KB | 12 KB |

The Cave 0.5 m build intentionally required an explicit
`--maximum-voxel-count 600000000`. This makes the memory cost visible rather
than silently lowering map resolution. Its 1.0 m derivative is the practical
initial integration artifact, while 0.5 m remains available for geometry and
clearance studies.

The Hospital collision materialization produced 540 collision instances from
69 mesh files, but voxelization stopped at a computed
`208 x 208 x 1515538028` grid. No partial map was accepted. The outlier geometry
must be removed by an explicit source migration based on model identity, not by
an arbitrary coordinate clamp.

## Free-Space Topology Evidence

Roadmap item 7 adds one generalized compiler for every static map:

```text
raw Occupancy3D + matching ESDF3D
  -> footprint-feasible clearance decomposition
  -> open-space regions + arbitrary portal voxel patches
  -> sparse medial passage segments
  -> versioned FreeSpaceTopology3D
```

The compiler uses no roof predicate, axis-aligned portal list, semantic lane, or
all-pairs portal graph. Every retained segment passes raw swept-footprint
validation. These deterministic baselines use a 4 m open-space clearance
threshold and the physical 0.82 m vehicle radius:

| Environment | Regions | Portals | Sparse segments | Compile wall time |
|---|---:|---:|---:|---:|
| Compact 3D fixture, 0.25 m | 2 | 2 | 1 | 3.7 s |
| Urban Circuit Practice 01, 0.5 m | 3 | 248 | 458 | 36.7 s |
| Cave Circuit Practice 01, 1.0 m | 3 | 20 | 33 | 20.0 s |
| Finals Prize Round World 07, 0.5 m | 5 | 676 | 1,321 | 78.3 s |

The Cave run rejected one connected interface containing 241,541 voxels. That
surface was a non-local open/constrained boundary, not a representable local
bottleneck portal. Urban and Finals also discarded respectively one and five
dangling portals after raw-unsafe segment removal. These are typed extraction
outcomes; the strict artifact validator was not weakened.

The static maps those runs compiled from, `static_r050` for Urban and Finals
and `static_r100` for Cave, were checked against their worlds and found wrong,
and have been withdrawn from `environment_manifest.yaml`: the three release
environments ship their source bundle only and fly no-static with the 3D
lidar. Roadmap item 11 is where a valid static map for a new environment is
built and validated; until then `compile_environment_topology.py` reports
that an environment has no static map, and the counts above are history.

The compact fixture commits its `world.topology3d` artifact. External topology
files are reproducible derived outputs under
`external/environment-artifacts/derived/`; their published Occupancy3D and
ESDF3D inputs remain the versioned distribution artifacts.

## Sources And Licenses

The local source set uses these upstream resources:

- Open Robotics Fuel worlds: [Finals Prize Round World 07 v1](https://fuel.gazebosim.org/1.0/OpenRobotics/worlds/Finals%20Prize%20Round%20World%2007/1),
  [Cave Circuit Practice 01 v2](https://fuel.gazebosim.org/1.0/OpenRobotics/worlds/Cave%20Circuit%20Practice%2001/2),
  [Urban Circuit Practice 01 v1](https://fuel.gazebosim.org/1.0/OpenRobotics/worlds/Urban%20Circuit%20Practice%2001/1),
  [Tunnel Circuit Practice 01 v1](https://fuel.gazebosim.org/1.0/OpenRobotics/worlds/Tunnel%20Circuit%20Practice%2001/1),
  [Cave World v1](https://fuel.gazebosim.org/1.0/OpenRobotics/worlds/Cave%20World/1),
  and [Industrial-Warehouse v4](https://fuel.gazebosim.org/1.0/OpenRobotics/worlds/Industrial-warehouse/4).
  World-level Fuel metadata reported CC BY 4.0 during retrieval; distributed
  transitive model licenses are pinned separately.
- [AWS RoboMaker Hospital World](https://github.com/aws-robotics/aws-robomaker-hospital-world) and [AWS RoboMaker Small Warehouse World](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world), both under the MIT license in their checked-out repositories.
- [OSRF Gazebo Models](https://github.com/osrf/gazebo_models) at commit `8163eb4b5e7e21985c6591d1c0bfb56468c0093f`, sparse-checkout of `sun` and `ground_plane`, under Apache-2.0.

The AWS repositories are archived legacy assets. Their source geometry is useful
for comparison, but their plugins, resource URIs, and rendering materials must
not be treated as native Gazebo Harmonic content.

## What Each World Loads, And Under Which Licence

Read on 2026-12-07 (roadmap item 57, stage 0): before the worlds are handed to another stack, every model,
mesh and texture a flown world loads is read against the licence recorded for it. What a world loads is taken
from the materializer's own reports of the derived world, not from the world's file; the tables below are
`tools/world_licences.py`'s output.

| World | Loads | Licences | How it reaches a user | Verdict |
|---|---|---|---|---|
| Urban Circuit Practice 01 | 33 Fuel models | 24 CC-BY-4.0 and 8 CC0-1.0 in the bundle's inventory; 2 CC-BY-4.0 downloaded | the released bundle (`environment-assets-urban-v1`), with `LICENSES.json` and `ATTRIBUTION.md`; the textures of Urban Platform (173 files) and Tunnel Tile 1 (2 files) from Fuel by the preparation | redistributable whole, with attribution |
| Cave Circuit Practice 01 | 44 Fuel models | 40 CC-BY-4.0, 5 CC0-1.0 (the world's own row among them) | the released bundle (`environment-assets-v1`) | redistributable whole, with attribution |
| Finals Prize Round World 07 | 82 Fuel models | 60 CC-BY-4.0, 23 CC0-1.0 (the world's own row among them) | the released bundle (`environment-assets-v1`) | redistributable whole, with attribution |
| The open sky (`open_sky_baylands`) | 2 Fuel models (baylands, 151 MB; Coast Water, 2 MB) and the autopilot's world file | CC-BY-4.0 both; the world file BSD-3-Clause | the world file in the repository (`environments/fixtures/open_sky_baylands/`), the two models from Fuel by the preparation | redistributable whole, with attribution |

No world loads a model at a version other than the recorded one, and none loads a model recorded nowhere. A
bundle's inventory lists what the bundle carries (`scripts/fuel_license_inventory.py` reads the materializer's
model files); the four models the preparation downloads instead (the manifest's `visual_dependencies`) are in
no bundle, and their licences, read from Fuel's metadata, are recorded in
`environments/licenses/visual_dependencies.json` (a test holds the manifest's list to it). So nothing a world
needs has to be left out of a distribution, and no script that fetches a withheld model is needed.

What the worlds are flown with, beside their own models:

| What | Where it comes from | Licence, read in | Redistributable |
|---|---|---|---|
| The vehicle's airframe, `x500` and `x500_base` (the propellers' and motors' meshes, `CF.png`) | PX4's simulation models (PX4/PX4-gazebo-models at `b6127f4`, under `external/PX4-Autopilot/Tools/simulation/gz/models/`); author Benjamin Perseghetti | BSD-3-Clause, "Copyright (c) 2022, Rudis Laboratories" (each model's own `LICENSE`) | yes, with the notice |
| The open sky's world file, from PX4's `baylands.sdf` | the same repository, `worlds/` | BSD-3-Clause, "Copyright (c) 2022, PX4 Autopilot for Drones" (its `LICENSE`) | yes, with the notice |
| The autopilot | PX4-Autopilot v1.17.0, cloned by `scripts/setup_px4_autopilot.sh` | BSD-3-Clause, "Copyright (c) 2012 - 2023, PX4 Development Team" (its `LICENSE`) | yes, with the notice; not carried by the repository |
| The sensors and the vehicle's assembly: `lidar_3d_v1`, `stereo_tof_v1`, `x500_lidar_3d` (no mesh of their own) | `drone_city_nav/models/` | MIT, "Copyright (c) 2026 Alexander Aglerimov" (`LICENSE`) | yes |
| The walking bodies (generated cylinders, no mesh) and the carried light (the model's own spot light) | `scripts/moving_bodies.py`, `scripts/carried_light.py` | MIT (the repository's) | yes |
| The dark hall (`world.sdf` and `texture.png` generated from a seeded noise) and the compact passage | `environments/fixtures/` | MIT (the repository's; the fixtures' READMEs) | yes |
| The truth grids, the distance fields, the topologies and the scenarios | the grids, fields and topologies built from the worlds' collision geometry by the repository's tools and carried by the map bundles; the scenarios in `drone_city_nav/config/` | the map bundles carry the world's attribution (a derived work of CC-BY-4.0 and CC0-1.0 models, `ATTRIBUTION.md` marks it modified); the scenarios MIT | yes, with attribution |

### `urban_circuit_practice_01`

The world: https://fuel.gazebosim.org/1.0/OpenRobotics/worlds/Urban%20Circuit%20Practice%2001, version 1, CC-BY-4.0 (Open Robotics, DARPA Subterranean Challenge environment assets). Recorded in the bundle's inventory: 32; the manifest's visual dependencies: 2; loaded today: 33; paths outside Fuel: 0.

| Resource | Owner | Version loaded | Version recorded | Licence | Files loaded (SDF, meshes, textures) | Reaches a user | Redistributable |
|---|---|---|---|---|---|---|---|
| Artifact Proximity Detector | OpenRobotics | 6 | 6 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Base Station | OpenRobotics | 9 | 9 | CC0-1.0 | 1, 2, 2 | in the released bundle | yes |
| Fiducial | OpenRobotics | 4 | 4 | CC0-1.0 | 1, 0, 0 | in the released bundle | yes |
| Gas | OpenRobotics | 5 | 5 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| JanSport Backpack Red | OpenRobotics | 6 | 6 | CC0-1.0 | 1, 1, 1 | in the released bundle | yes |
| Rescue Randy Sitting | OpenRobotics | 8 | 8 | CC0-1.0 | 1, 1, 1 | in the released bundle | yes |
| Samsung J8 Black | OpenRobotics | 9 | 9 | CC0-1.0 | 1, 1, 1 | in the released bundle | yes |
| Tunnel Tile 1 | OpenRobotics | 5 | 5 | CC-BY-4.0 | 0, 0, 2 | downloaded from Fuel by the preparation | yes, with attribution |
| Tunnel Tile Blocker | OpenRobotics | 12 | 12 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Urban 2 Story | OpenRobotics | 14 | 14 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban 2 Story Large Side 1 | OpenRobotics | 10 | 10 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban 2 Story Large Side 1 Lights | OpenRobotics | 12 | 12 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban 2 Story Large Side 2 | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban 2 Story Lights | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban Bend Left | OpenRobotics | 8 | 8 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Urban Circuit Practice 01 | OpenRobotics | - | 1 | CC-BY-4.0 | none (named by the world's file alone) | in the released bundle | yes, with attribution |
| Urban Elevation Up | OpenRobotics | 11 | 11 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Large Room Split | OpenRobotics | 11 | 11 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Large Room Split Lights | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban Platform | OpenRobotics | 3 | 3 | CC-BY-4.0 | 0, 0, 173 | downloaded from Fuel by the preparation | yes, with attribution |
| Urban Service Room | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Service Room Centered | OpenRobotics | 6 | 6 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Service Room Lights | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban Service Room Straight | OpenRobotics | 6 | 6 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Service Room Straight Lights | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban Stairwell Platform Centered | OpenRobotics | 14 | 14 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Stairwell Platform Centered Lights | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban Starting Area | OpenRobotics | 13 | 13 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Straight | OpenRobotics | 8 | 8 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Urban Straight Door Right Extension | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Straight Door Right Extension Lights | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban Straight Door Right Flipped | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Straight Door Right Flipped Lights | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Vent | OpenRobotics | 10 | 10 | CC-BY-4.0 | 1, 1, 3 | in the released bundle | yes, with attribution |

In one line: 33 resources loaded, 0 of them recorded nowhere, 0 at a version other than the recorded one.

### `cave_circuit_practice_01`

The world: https://fuel.gazebosim.org/1.0/OpenRobotics/worlds/Cave%20Circuit%20Practice%2001, version 2, CC-BY-4.0 (Open Robotics, DARPA Subterranean Challenge environment assets). Recorded in the bundle's inventory: 45; the manifest's visual dependencies: 0; loaded today: 44; paths outside Fuel: 0.

| Resource | Owner | Version loaded | Version recorded | Licence | Files loaded (SDF, meshes, textures) | Reaches a user | Redistributable |
|---|---|---|---|---|---|---|---|
| Artifact Proximity Detector | OpenRobotics | 6 | 6 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Base Station | OpenRobotics | 9 | 9 | CC0-1.0 | 1, 2, 2 | in the released bundle | yes |
| Cave 2 Way 01 Type A | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave 3 Way 01 Type A | OpenRobotics | 10 | 10 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave 3 Way 02 Type A | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave 3 Way Elevation 01 Type A | OpenRobotics | 13 | 13 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave 3 Way Elevation 02 Lights Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Cave 3 Way Elevation 02 Type A | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave 3 Way Elevation 03 Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave 4 Way 01 Type A | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Cap Type A | OpenRobotics | 6 | 6 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Cavern Type A | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Circuit Practice 01 | OpenRobotics | - | 2 | CC-BY-4.0 | none (named by the world's file alone) | in the released bundle | yes, with attribution |
| Cave Corner 01 Type A | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Corner 02 Lights Type A | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Cave Corner 02 Type A | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Corner 03 Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Corner 04 Type A | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Elevation 01 Type A | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Elevation 02 Type A | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Elevation Corner Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Elevation Straight Lights Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Cave Elevation Straight Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Split Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Starting Area Type B | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Straight Shift Type A | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Straight Type A | OpenRobotics | 10 | 10 | CC-BY-4.0 | 1, 1, 15 | in the released bundle | yes, with attribution |
| Cave Transition Type A to and from Type B | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Transition Type A to and from Type B Lights | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Cave U Turn 01 Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave U Turn Elevation Type A | OpenRobotics | 11 | 11 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Vertical Shaft Cantilevered Type A | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Vertical Shaft Dead End Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Vertical Shaft Straight Bottom Lights Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Cave Vertical Shaft Straight Bottom Type A | OpenRobotics | 10 | 10 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Vertical Shaft Straight Top Type A | OpenRobotics | 10 | 10 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Vertical Shaft Type A | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Climbing Helmet With Light | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 4 | in the released bundle | yes, with attribution |
| Climbing Rope | OpenRobotics | 6 | 6 | CC-BY-4.0 | 1, 1, 3 | in the released bundle | yes, with attribution |
| Fiducial | OpenRobotics | 4 | 4 | CC0-1.0 | 1, 0, 0 | in the released bundle | yes |
| JanSport Backpack Red | OpenRobotics | 6 | 6 | CC0-1.0 | 1, 1, 1 | in the released bundle | yes |
| Large Rock Fall | OpenRobotics | 4 | 4 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Medium Rock Fall | OpenRobotics | 5 | 5 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Rescue Randy Sitting | OpenRobotics | 8 | 8 | CC0-1.0 | 1, 1, 1 | in the released bundle | yes |
| Samsung J8 Black | OpenRobotics | 9 | 9 | CC0-1.0 | 1, 1, 1 | in the released bundle | yes |

In one line: 44 resources loaded, 0 of them recorded nowhere, 0 at a version other than the recorded one.

### `finals_prize_round_world_07`

The world: https://fuel.gazebosim.org/1.0/OpenRobotics/worlds/Finals%20Prize%20Round%20World%2007, version 1, CC-BY-4.0 (Open Robotics, DARPA Subterranean Challenge environment assets). Recorded in the bundle's inventory: 83; the manifest's visual dependencies: 0; loaded today: 82; paths outside Fuel: 0.

| Resource | Owner | Version loaded | Version recorded | Licence | Files loaded (SDF, meshes, textures) | Reaches a user | Redistributable |
|---|---|---|---|---|---|---|---|
| Artifact Proximity Detector | OpenRobotics | 6 | 6 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Black and Decker Cordless Drill | OpenRobotics | 6 | 6 | CC0-1.0 | 1, 1, 1 | in the released bundle | yes |
| Cave 3 Way 01 Type A | OpenRobotics | 10 | 10 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave 3 Way Elevation 01 Type A | OpenRobotics | 13 | 13 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave 4 Way 01 Type A | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Cap Type A | OpenRobotics | 6 | 6 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Cap Type B | OpenRobotics | 6 | 6 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Corner 01 Type A | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Corner 02 Type A | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Corner 03 Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Corner 03 Type A Lights | OpenRobotics | 4 | 4 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Cave Elevation Lights Type B | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Cave Elevation Type B | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Straight Shift Type A | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Straight Type A | OpenRobotics | 10 | 10 | CC-BY-4.0 | 1, 1, 12 | in the released bundle | yes, with attribution |
| Cave Transition Type A to and from Type B | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave Transition Type A to and from Type B Lights | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Cave Tunnel Transition | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 24 | in the released bundle | yes, with attribution |
| Cave U Turn 01 Type A | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Cave U Turn Elevation Type A | OpenRobotics | 11 | 11 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Climbing Helmet With Light | OpenRobotics | 9 | 9 | CC-BY-4.0 | 1, 1, 4 | in the released bundle | yes, with attribution |
| Climbing Rope | OpenRobotics | 6 | 6 | CC-BY-4.0 | 1, 1, 3 | in the released bundle | yes, with attribution |
| Constrained Tunnel Tile Short | OpenRobotics | 9 | 9 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Dust Emitter Dense | OpenRobotics | 5 | 5 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Fiducial | OpenRobotics | 4 | 4 | CC0-1.0 | 1, 0, 0 | in the released bundle | yes |
| Finals Prize Round World 07 | OpenRobotics | - | 1 | CC-BY-4.0 | none (named by the world's file alone) | in the released bundle | yes, with attribution |
| Finals Staging Area | OpenRobotics | 15 | 15 | CC-BY-4.0 | 1, 1, 20 | in the released bundle | yes, with attribution |
| Fire Extinguisher | OpenRobotics | 5 | 5 | CC0-1.0 | 1, 1, 1 | in the released bundle | yes |
| Fog Emitter2 | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Gas | OpenRobotics | 5 | 5 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| JanSport Backpack Red | OpenRobotics | 6 | 6 | CC0-1.0 | 1, 1, 1 | in the released bundle | yes |
| Large Rock Fall | OpenRobotics | 4 | 4 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Medium Rock Fall | OpenRobotics | 5 | 5 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Rail Tunnel Corner | OpenRobotics | 5 | 5 | CC0-1.0 | 1, 1, 3 | in the released bundle | yes |
| Rail Tunnel Elevation | OpenRobotics | 7 | 7 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Rail Tunnel End | OpenRobotics | 5 | 5 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Rail Tunnel Straight | OpenRobotics | 5 | 5 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Rescue Randy Sitting | OpenRobotics | 8 | 8 | CC0-1.0 | 1, 1, 1 | in the released bundle | yes |
| Rough Tunnel Tile 4-way Intersection | OpenRobotics | 11 | 11 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Rough Tunnel Tile Vertical Shaft | OpenRobotics | 15 | 15 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Samsung J8 Black | OpenRobotics | 9 | 9 | CC0-1.0 | 1, 1, 1 | in the released bundle | yes |
| SubT Challenge Cube | OpenRobotics | 5 | 5 | CC-BY-4.0 | 1, 1, 1 | in the released bundle | yes, with attribution |
| Tunnel Tile 1 | OpenRobotics | 5 | 5 | CC-BY-4.0 | 1, 1, 32 | in the released bundle | yes, with attribution |
| Tunnel Tile 2 | OpenRobotics | 16 | 16 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Tunnel Tile 2 Lights | OpenRobotics | 2 | 2 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Tunnel Tile 2 Rails | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Tunnel Tile 4 | OpenRobotics | 12 | 12 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Tunnel Tile 5 | OpenRobotics | 14 | 14 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Tunnel Tile 5 Lights | OpenRobotics | 2 | 2 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Tunnel Tile 5 Rails | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Tunnel Tile 6 | OpenRobotics | 16 | 16 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Tunnel Tile 6 Lights | OpenRobotics | 2 | 2 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Tunnel Tile 6 Rails | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Tunnel Tile 7 | OpenRobotics | 16 | 16 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Tunnel Tile Blocker | OpenRobotics | 12 | 12 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Universal Shift 2.5x2.5 | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Universal Shift 5x5 | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Universal Straight 10 | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Universal Straight 2.5 | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Universal Straight 5 | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 1, 9 | in the released bundle | yes, with attribution |
| Urban 2 Story | OpenRobotics | 14 | 14 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban 2 Story Lights | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban 3-Way Right Intersection | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban 4way Intersection | OpenRobotics | 9 | 9 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Urban Bend Left | OpenRobotics | 8 | 8 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Urban Bend Right | OpenRobotics | 8 | 8 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Urban Cave Transition | OpenRobotics | 4 | 4 | CC-BY-4.0 | 1, 1, 26 | in the released bundle | yes, with attribution |
| Urban Cave Transition 2 | OpenRobotics | 13 | 13 | CC-BY-4.0 | 1, 1, 4 | in the released bundle | yes, with attribution |
| Urban Cave Transition Lights | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban Elevation Up | OpenRobotics | 11 | 11 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Elevation Up Lights | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban Platform | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 1, 163 | in the released bundle | yes, with attribution |
| Urban Platform Open | OpenRobotics | 11 | 11 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Service Room Centered | OpenRobotics | 6 | 6 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Stairwell Platform Centered | OpenRobotics | 14 | 14 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Stairwell Platform Centered Lights | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban Straight | OpenRobotics | 8 | 8 | CC0-1.0 | 1, 1, 0 | in the released bundle | yes |
| Urban Straight Door Left | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Straight Door Right Extension | OpenRobotics | 7 | 7 | CC-BY-4.0 | 1, 1, 0 | in the released bundle | yes, with attribution |
| Urban Straight Door Right Extension Lights | OpenRobotics | 8 | 8 | CC-BY-4.0 | 1, 0, 0 | in the released bundle | yes, with attribution |
| Urban Tunnel Transition | OpenRobotics | 5 | 5 | CC-BY-4.0 | 1, 1, 4 | in the released bundle | yes, with attribution |
| Urban Tunnel Transition 2 | OpenRobotics | 17 | 17 | CC-BY-4.0 | 1, 1, 22 | in the released bundle | yes, with attribution |
| Vent | OpenRobotics | 10 | 10 | CC-BY-4.0 | 1, 1, 3 | in the released bundle | yes, with attribution |

In one line: 82 resources loaded, 0 of them recorded nowhere, 0 at a version other than the recorded one.

### `open_sky_baylands`

The world: repository:environments/fixtures/open_sky_baylands/world.sdf, version 1, CC-BY-4.0 (Open Robotics (the baylands and Coast Water models of Fuel); the world file the PX4 project's, BSD-3-Clause). Recorded in the bundle's inventory: 0; the manifest's visual dependencies: 2; loaded today: 2; paths outside Fuel: 0.

| Resource | Owner | Version loaded | Version recorded | Licence | Files loaded (SDF, meshes, textures) | Reaches a user | Redistributable |
|---|---|---|---|---|---|---|---|
| baylands | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 3, 25 | downloaded from Fuel by the preparation | yes, with attribution |
| Coast Water | OpenRobotics | 3 | 3 | CC-BY-4.0 | 1, 0, 0 | downloaded from Fuel by the preparation | yes, with attribution |

In one line: 2 resources loaded, 0 of them recorded nowhere, 0 at a version other than the recorded one.

## Versioned Distribution Contract

Large environment binaries are not stored in normal Git history. The manifest
pins, for every distributed environment:

- upstream URL and version;
- world SPDX license identifier, license URL, and attribution;
- a committed SHA-pinned license inventory for every transitive Fuel resource;
- classification and project role;
- artifact filename, byte size, and SHA-256;
- map resolution, origin, dimensions, collision triangles, occupied voxels,
  and occupied chunks;
- independent SHA-256 contracts for Occupancy3D and ESDF3D;
- the complete generalized-topology compiler profile and deterministic expected
  region, portal, and sparse-segment counts.

The release registry contains six deterministic bundles split between the
immutable core and Urban releases:

| Release | Artifact | Approximate compressed size |
|---|---|---:|
| `environment-assets-v1` | Finals Prize Round World 07 source | 565 MB |
| `environment-assets-v1` | Finals Prize Round World 07 0.5 m static map | 39 MB |
| `environment-assets-v1` | Cave Circuit Practice 01 source | 99 MB |
| `environment-assets-v1` | Cave Circuit Practice 01 1.0 m static map | 11 MB |
| `environment-assets-urban-v1` | Urban Circuit Practice 01 source | 32 MB |
| `environment-assets-urban-v1` | Urban Circuit Practice 01 0.5 m static map | 9.9 MB |

Each source bundle contains the selected Fuel world and the exact transitive
model versions needed by its physical geometry. Each map bundle contains the
Occupancy3D, ESDF3D, normalized generation reports, attribution, and a
per-member checksum manifest. Every bundle also carries `LICENSES.json`; the
Finals inventory contains 60 CC-BY-4.0 and 23 CC0-1.0 resources, while the Cave
inventory contains 40 CC-BY-4.0 and 5 CC0-1.0 resources. The Urban inventory
contains 24 CC-BY-4.0 and 8 CC0-1.0 resources. Archives use stable ordering,
timestamps, ownership, permissions, and gzip metadata.

Every published release and its URL are recorded in `artifact_releases`; each
external environment references one release by typed ID. Verified local mirrors
remain under `external/environment-artifacts/releases/` and are ignored by Git.
With the selected release marked `published`, a fresh checkout can download the
exact SHA-pinned files when no local mirror is available.

The repository-owned compact fixture is stored under
`environments/fixtures/compact_3d_passage/`. Its horizontal corridor, roof
opening, and vertical shaft use only SDF boxes and have no external resources.
Its source, collision-only SDF, Occupancy3D, ESDF3D, and FreeSpaceTopology3D are
small enough to keep in Git and are checked by both Python contract tests and
C++ loaders.

List and verify the complete local contract:

```bash
./scripts/dev_shell.sh python3 scripts/manage_environment_assets.py list
./scripts/dev_shell.sh python3 scripts/manage_environment_assets.py verify
```

Install one artifact from the verified local mirror, or from the published
release after `published` becomes `true`:

```bash
./scripts/dev_shell.sh python3 scripts/manage_environment_assets.py fetch \
  --environment finals_prize_round_world_07 --artifact source
```

Rebuild one release environment after intentionally changing source inputs or
map generation. Omitting `--environment` rebuilds every configured release:

```bash
./scripts/dev_shell.sh python3 scripts/build_environment_release.py \
  --environment urban_circuit_practice_01 --update-manifest
```

Refresh the pinned Fuel metadata only when source dependency versions change:

```bash
./scripts/dev_shell.sh python3 scripts/resolve_environment_licenses.py \
  --environment finals_prize_round_world_07
./scripts/dev_shell.sh python3 scripts/resolve_environment_licenses.py \
  --environment cave_circuit_practice_01
./scripts/dev_shell.sh python3 scripts/resolve_environment_licenses.py \
  --environment urban_circuit_practice_01
```

The builder updates all artifact and repository-fixture hashes atomically in the
typed manifest. Publishing is intentionally a separate authenticated operation;
the repository workflow never pushes a release implicitly.

## Reproducible Import Pipeline

Build through the project container first:

```bash
./scripts/build.sh
```

Materialize one source world into an include-free, collision-only SDF. Every
mesh URI becomes relative to the generated SDF, nested poses are composed, static
collision instances are flattened, and unsupported or unresolved geometry is a
hard error:

```bash
./scripts/dev_shell.sh python3 scripts/materialize_sdf_collisions.py \
  --world "external/environment-candidates/fuel/fuel.gazebosim.org/openrobotics/worlds/finals%20prize%20round%20world%2007/1/final_event_07.sdf" \
  --fuel-cache external/environment-candidates/fuel \
  --model-path external/environment-candidates/sources/gazebo_models \
  --output-sdf external/environment-candidates/work/final_event_07_collisions.sdf \
  --report external/environment-candidates/work/final_event_07_materialization.json
```

Voxelize the physical collision triangles without clearance inflation:

```bash
./scripts/dev_shell.sh ./build/drone_city_nav/voxelize_sdf_collisions \
  --sdf external/environment-candidates/work/final_event_07_collisions.sdf \
  --output external/environment-candidates/work/final_event_07_r050.occupancy3d \
  --report external/environment-candidates/work/final_event_07_r050_voxelization.json \
  --resolution-m 0.5 --margin-m 2
```

Generate the normal project ESDF cache:

```bash
./scripts/dev_shell.sh ./build/drone_city_nav/generate_static_esdf_cache \
  --occupancy external/environment-candidates/work/final_event_07_r050.occupancy3d \
  --output external/environment-candidates/work/final_event_07_r050.esdf3d \
  --maximum-distance-m 26 --workers 8
```

Compile and verify the sparse topology from any manifest environment after its
static-map artifact is installed:

```bash
./scripts/dev_shell.sh python3 scripts/compile_environment_topology.py \
  --environment finals_prize_round_world_07 --static-map r050
```

`voxelize_sdf_collisions` supports collision meshes, boxes, and planes. It uses
exact triangle-versus-voxel intersection tests rather than marking every cell in
a triangle AABB. Output dimensions and the total dense domain are checked before
allocation. The map fingerprint covers both the path-independent materialized
SDF and every unique collision mesh. Rebuilding the same unpacked source in a
different root therefore produces byte-identical Occupancy3D and ESDF3D. The
sparse Occupancy3D writer emits raw physical voxels only. Manifest checksums bind
the topology compiler to the exact installed map encoding and reject stale local
installations before compilation.

## Current Limits And Next Decision

- Urban Circuit Practice 01 retains the previously validated static artifacts
  and historical three-run result. Its current point-to-point and cooperative
  entrypoints intentionally use no static map, 3D lidar, online obstacle memory,
  and persistent full-3D planning evidence. The environment preparer materializes the
  physical and visual worlds without installing or exporting static navigation
  artifacts in this mode.
- Urban visual resources are materialized into a local Harmonic world. Finals
  and Cave visual behavior has not yet received equivalent mission-level GUI
  validation.
- Finals Prize Round World 07 and Cave Circuit Practice 01 do not yet define
  production mission starts, goals, launch selection, or flight-envelope bounds.
- The Urban no-static point-to-point and cooperative entrypoints are the
  external environment acceptance targets for persistent full-3D navigation.
- A valid static topology proves deterministic extraction and raw-safe internal
  segments. End-to-end reachability still requires a scenario-level run and a
  completed passage lifecycle or geometry event.

Keep Finals Prize Round World 07 as the primary advanced-passage integration
target and Cave Circuit Practice 01 as the vertical-shaft stress target. Urban
Circuit Practice 01 remains the smaller end-to-end static cooperative baseline;
it does not replace the generated city fixture.
