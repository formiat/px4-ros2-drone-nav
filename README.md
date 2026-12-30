# PX4 ROS 2 Drone Navigation

[![Ask DeepWiki](https://deepwiki.com/badge.svg)](https://deepwiki.com/formiat/px4-ros2-drone-nav)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25420960.svg)](https://doi.org/10.5281/zenodo.25420960)

![An autonomous drone flies through an unlit hall: the world and the frame of its camera on the left, the obstacle memory it builds and the route it flies on the right](docs/media/flight_hall.gif)

Twelve seconds of an ordinary flight in real time (r4287: the stereo set, no
GNSS, no lidar, no map). On the left the unlit hall and the frame of the
vehicle's camera; on the right what the vehicle knows, the obstacle memory it
builds, and where it goes, its route.

This repository is an open-source autonomous navigation stack for quadcopters
(quadrotor UAVs) on PX4 and ROS 2: the algorithms that localize the drone, map
its surroundings, plan a path and avoid obstacles without GPS. The main
package is `drone_city_nav`, an ament CMake package built with `colcon`.

An autonomous UAV, a PX4 quadrotor in offboard mode, navigates GNSS-denied
indoor and underground spaces with no prior map. It localizes by stereo
visual-inertial odometry (VIO, a stereo MSCKF) or, on the lidar profile, by
lidar-inertial odometry (LIO), each bounding its drift by relocalization
against a map of its own and by loop closures over a pose graph of its
keyframes. It maps obstacles into a 3D voxel occupancy grid built
in flight, plans with a persistent D* Lite 3D path planner, and avoids
collisions with a GPU MPPI local planner (model predictive path integral, a
sampling-based MPC) under a braking contract tied to the measured sensor
range. Simulated in Gazebo Harmonic with PX4 SITL on the DARPA SubT Urban
Circuit location.

## Demo Video

[![Autonomous drone in a dark building, lit by its own light: 420 m, no GNSS, no lidar, no map](https://img.youtube.com/vi/WlpePGmt19A/maxresdefault.jpg)](https://www.youtube.com/watch?v=WlpePGmt19A)

[Watch on YouTube](https://www.youtube.com/watch?v=WlpePGmt19A): point-to-point
flight through the unlit Urban Circuit Practice 01 location, lit only by the
light the vehicle carries, with no static map, no GNSS and no lidar, on the
forward stereo pair, time-of-flight rangefinders and the IMU; 420 m at a mean
1.8 m/s. The left half is the world as it is, the right half is RViz with what
the vehicle knows and decides ([docs/rviz.md](docs/rviz.md)), the whole flight
uncut in real time, as recorded for v0.5.0 (October 2026).

## At A Glance

Measured in the simulator and judged by the simulator's truth, never by the
vehicle's own estimate (v0.11.0, [`CHANGELOG.md`](CHANGELOG.md)):

- **No GNSS, no prior map, no lidar by default**: a forward stereo pair,
  time-of-flight rangefinders and an IMU; a 3D lidar set is a second profile.
- **Mean flight speed** through the DARPA SubT Urban Circuit location: 1.4 m/s
  on the stereo set, 2.5 m/s on the lidar; 9.8 m/s over open ground.
- **The release's set of forty-three flights** in a town, a cave, a tunnel
  world and over open ground without a contact; any contact with a surface
  counts as a crash.
- **Missions**: fly to a point, survey a volume and come home with the map,
  patrol a route lap after lap, inspect an object's surface from a set
  distance, return home when the goal is proven unreachable or the carried
  light fails.
- **Onboard budget** on a workstation: 2.7 cores, 0.8 GiB of memory and
  0.2 GiB of GPU memory ([docs/resource_budget.md](docs/resource_budget.md));
  no onboard computer has run it.

## Quick Start

On a Linux host with Docker, git and the NVIDIA container runtime, one script
prepares a fresh clone and starts the urban point-to-point simulation:

```bash
git clone https://github.com/formiat/px4-ros2-drone-nav.git
cd px4-ros2-drone-nav
./scripts/bootstrap.sh
```

It builds the dev image, clones PX4 Autopilot into `external/`, builds PX4
SITL and the workspace inside the container, fetches the versioned urban
environment assets, and launches the Gazebo GUI flight. `--headless` runs the
same flight headless with the mission check; `--no-run` only prepares. Every
step is skipped when its result already exists, so the script can be rerun.
The first run downloads several gigabytes and builds for tens of minutes.
Every scenario the repository can run, with one command and a description of
what it shows, is listed in [`docs/scenarios.md`](docs/scenarios.md).

The GUI run needs no `xhost` grant: the container carries no X authority cookie
of its own, so `scripts/container_run.sh` mounts the one the session uses
read-only and names it in `XAUTHORITY`. On a Wayland session that is the
compositor's file under `/run/user`, which is why `DISPLAY` must be set and
XWayland running. If no window appears, the reason is usually the first lines
of `log/gz_gui_drone_nav.log`; the server's own output is in
`log/gz_drone_nav.log`. Stop everything with `./scripts/stop_sim.sh`.

To keep the windows off the desktop while somebody works at the machine, run
the command through `tools/virtual_display.sh`: every window opens on a
virtual X display (Xvfb) and is looked at by screenshots
(`DISPLAY=:99 import -window root picture.png`). The recordings are rendered
there too (`tools/virtual_display.sh tools/render_flight.sh ...`), on the GPU
once `tools/virtual_display.sh --install` has unpacked VirtualGL (the host
needs `xvfb`, see [`docs/installation.md`](docs/installation.md)); without it
the windows are drawn in software, which is enough to look at them and too
slow to record.

## Design Invariants

What the navigation never does, whatever the task
([`docs/specification.md`](docs/specification.md), rows I1 to I8):

- **Unknown space is free** (I1). Space the sensor has not looked at costs
  nothing and is closed by nothing: no penalty, no inflation, no gate. The
  protection there is the braking contract (the vehicle can always stop
  inside what its sensor has measured), not the map.
- **A prohibition is a measurement** (I2). Space is closed only where the
  sensor saw a surface, or looked and could not see (smoke, darkness, glare).
  Nothing is closed by configuration, by knowledge of the location or by the
  vehicle's history.
- **No latch on the vehicle's history** (I3). No hold or release gate; the
  vehicle's own position and the path it has observed are never closed.
- Vertical motion is free (I4); the code does not adapt to a location (I5);
  safety comes before speed and is not bought by flying slowly everywhere (I6).

## Status And Safety

This project is a simulation-oriented research and development stack. It is
tested with PX4 SITL in Gazebo and is not certified or validated for real
aircraft operation.

Use it as a planning, simulation, and offboard-control testbed. Do not use it
on physical drones without a separate safety review, hardware-specific failsafe
design, controlled test environment, and compliance with local regulations.

What the ordinary flight carries and does (no lidar, no GNSS, a light of its
own, the clear location) is in
[docs/overview.md](docs/overview.md#what-the-ordinary-flight-is); what cost
the most flights to learn is in
[docs/integration_notes.md](docs/integration_notes.md).

## Roadmap

The roadmap is [`docs/roadmap.md`](docs/roadmap.md); what is known to be wrong
or unfinished is in [`docs/technical_debt.md`](docs/technical_debt.md); the
requirements a flight is judged by, the navigation invariants and the numbers
the work relies on, each with who set it and why, are in
[`docs/specification.md`](docs/specification.md).

## Releases

Code releases are tagged `vMAJOR.MINOR.PATCH` on `main` and described in
[`CHANGELOG.md`](CHANGELOG.md); environment asset bundles carry their own
`environment-assets-*` tags. The current release is `v0.11.0`: the
failsafe's last layer, a safety area the flight supervisor holds the vehicle
to on the autopilot's own position; the inspection of an object that stands
by itself, every face of it or the one the command names, each frame's
distance held by the scan; stops that are approached and not passed; on the
lidar set with the camera block beside the lidar, an axis the scans do not
observe held by the forward stereo pair and the heading by the magnetometer;
clearance laws that read the memory's occupied voxels; the whole set of
forty-three flights without a contact. The known limits are named in the release's
entry. The ordinary flight is the clear location, without GNSS and
with no static map, under the imperfections profile. Each flight's runtime manifest records the package
version and `git describe`.

## Documentation

The same pages as a site, with an `llms.txt` for assistants:
<https://formiat.github.io/px4-ros2-drone-nav/>.

The main documentation set starts at `docs/overview.md`. A newcomer's path of six steps starts at
[`docs/guide/01_basics.md`](docs/guide/01_basics.md), with a map of the architecture beside it
([`docs/guide/architecture_map.md`](docs/guide/architecture_map.md)); how other open projects solve the same
problems is in [`docs/related_work.md`](docs/related_work.md).

Key pages:

- `docs/guide/01_basics.md`
- `docs/missions.md`
- `docs/scenarios.md`
- `docs/installation.md`
- `docs/build_and_run.md`
- `docs/commands.md` (every approved command)
- `docs/build_system.md` (the build system, the dependencies, formatting and static analysis)
- `docs/flight_speed_profile.md`
- `docs/spectator_demos.md`
- `docs/integration_notes.md`
- `docs/gazebo_simulation.md`
- `docs/architecture.md`
- `docs/roadmap.md`
- `docs/related_work.md`
- `docs/forks.md`
- `docs/release_process.md`
- `docs/navigation_pipeline.md`
- `docs/world3d.md`
- `docs/environment_candidates.md`
- `environments/environment_manifest.yaml`
- `docs/trajectory_optimization.md`
- `docs/drone_control.md`
- `docs/flight_supervisor.md`
- `docs/supervisor_interface.md`
- `docs/terminal_capture.md`
- `docs/replanning.md`
- `docs/obstacle_mapping.md`
- `docs/camera_perception.md`
- `docs/configuration.md`
- `docs/diagnostics.md`
- `docs/testing.md`
- `docs/development.md`
- `docs/troubleshooting.md`
- `docs/performance.md`
- `docs/hardware_builds.md`
- `docs/design_questions.md`
- `docs/technical_debt.md`
- `docs/autonomous_development.md` (how agents develop and debug this
  project with the least call on people: the goal, the registers, the
  flights, the reports)
- `docs/goal_writing.md` (how the brief for an unattended session is written)
- `tools/README.md` (the scripts the acceptance flights are launched and
  read with)

**Keywords:** UAV, drone, quadcopter, quadrotor, multirotor, open source, PX4,
ROS 2, Gazebo, SITL,
autonomous navigation, GNSS-denied, GPS-denied, indoor navigation,
visual-inertial odometry (VIO), MSCKF, stereo depth, lidar-inertial odometry
(LIO), SLAM, relocalization, EKF, occupancy mapping, ESDF, path planning,
D* Lite, MPPI, model predictive control, obstacle avoidance, collision
avoidance, return to home, DARPA SubT.

## Author And Contact

Alexander Aglerimov.

- Email: <formiat95@gmail.com>
- Telegram: <https://t.me/formiat>
- LinkedIn: <https://www.linkedin.com/in/formiat>
- CV: <https://formiat.github.io/autoCV/cv.pdf>
- YouTube: <https://www.youtube.com/@formiat>
- Reddit: <https://www.reddit.com/user/formiat>
- GitHub: <https://github.com/formiat>

Questions, reports of what does not work and offers of work are welcome
through any of them; defects and proposals for the repository itself are
best as GitHub issues.
