# Installation And Host Requirements

The supported workflow is container-based. The host provides Docker, display
access for GUI runs, and access to the repository files. ROS 2, Gazebo, PX4
messages, and build tools are provided by the project container image.

## Supported Host

The repository is developed for a Linux host. The scripts assume:

- a POSIX shell environment;
- Docker with permission to run containers;
- X11 or Wayland/XWayland support for GUI runs;
- a local checkout with normal user ownership.

The project may work on other host distributions, but the documented path is
the repository Docker workflow.

## Required Host Packages

Install at least:

- `docker` or Docker Engine from your distribution/vendor;
- `git`;
- a shell with standard GNU/Linux command-line tools.

For GUI simulation, the host must allow containerized GUI applications to reach
the display server. The scripts handle the common X11 case; Wayland setups
usually need XWayland compatibility.

Optional, for windows off the desktop (`tools/virtual_display.sh`: a GUI run
or the rendering of a recording on a virtual display while somebody works at
the machine):

```bash
sudo apt install xvfb imagemagick curl
./tools/virtual_display.sh --install
```

`xvfb` is the virtual X display, `imagemagick` gives `import` for its
screenshots, and the second command checks that the host has what the tool
needs and unpacks VirtualGL into `log/tools/virtualgl` (with it the recording
windows draw on the GPU there; nothing is installed into the system). Nothing
else in the repository needs these packages.

## Docker Access

The user running the scripts must be able to run Docker. Usually this means the
user is in the `docker` group:

```bash
docker ps
```

If this fails with a permission error, fix host Docker permissions before using
the project scripts.

## What Not To Install On The Host

Do not install or depend on host ROS 2, host Gazebo, or host PX4 packages for
normal development. The dev image provides the supported environment.

Avoid mixing host and container build artifacts. The repository scripts run the
container with the current UID/GID so generated files remain owned by the host
user.

## Build The Dev Image

If the image is missing or needs to be refreshed:

```bash
./scripts/build_dev_image.sh
./scripts/build_dev_rust_image.sh
```

The second script puts the Rust layer (`docker/Dockerfile.rust`) over the first one's image, as
`drone-gazebo-dev-rust:latest`, the image the workflow scripts run: the pinned Rust toolchain, the colcon
extensions that build a cargo package, and the Rust message generator with the message code `rclrs` reads, under
`/opt/ros_rust`. The layers below it are the first image's own, so rebuilding the layer changes nothing a flight
runs on. The workspace's Rust package is `drone_fault_relays` (the simulator's fault relays); `make build` builds
it with the C++ packages, and cargo keeps the crates it downloads under `build/cargo-home`.

Common workflow scripts also use the container entrypoint and can build or use
the configured image depending on the local setup.

The container entrypoint sources the supported ROS and `px4_msgs` setup files
automatically:

```text
/opt/ros/${ROS_DISTRO}/setup.bash
/opt/px4_msgs_ws/install/setup.bash
/opt/ros_rust/local_setup.bash
```

You should not need to source these files manually. Use `ROS_SETUP_FILE` or
`PX4_MSGS_SETUP_FILE` only when deliberately testing a non-standard container
or dependency install.

## First Sanity Check

From the repository root, one script prepares everything and runs the urban
point-to-point flight:

```bash
./scripts/bootstrap.sh
```

It checks the host tools and the NVIDIA runtime, builds the dev image if it is
missing (with its Rust layer), clones PX4 Autopilot v1.17.0 into `external/PX4-Autopilot` (the setup
script then gives the client's IMU topic a rate limit of 1000 Hz in its
`dds_topics.yaml`, so the stack reads every sample; specification K53) and builds
`px4_sitl` there inside the container, clones px4-ros2-interface-lib into
`external/px4-ros2-interface-lib` (below), builds the workspace, fetches the
versioned `urban_circuit_practice_01` assets, then launches the GUI flight
(`--headless` for the headless mission check, `--no-run` to stop after the
preparation). Each step is skipped when its result is already in place.

The same steps by hand:

```bash
./scripts/build_dev_image.sh
./scripts/build_dev_rust_image.sh
./scripts/setup_px4_autopilot.sh
./scripts/dev_shell.sh make -C external/PX4-Autopilot px4_sitl
./scripts/setup_px4_ros2_interface_lib.sh
./scripts/build.sh
./scripts/test.sh
```

The library that registers the stack as a mode of PX4's own (specification
K91, the launch's `px4_external_mode`, `PX4_EXTERNAL_MODE=true` for a flight):
[px4-ros2-interface-lib](https://github.com/Auterion/px4-ros2-interface-lib)
by Auterion, BSD-3-Clause, at `b6d52ad120f68fbe82c9039f85e52c2a8d868083`, the
head of its `release/1.17` branch, which pins `px4_msgs` to `release/1.17`, the
messages of PX4 v1.17.0 (the library's own
`scripts/check-message-compatibility.py` reads them compatible).
`scripts/setup_px4_ros2_interface_lib.sh` clones it at that commit, and every
build of the workspace builds its package `px4_ros2_cpp` in the container
beside `drone_city_nav`.

For a simulator sanity check:

```bash
./scripts/sim_urban_point_to_point_headless.sh
```

For a GUI sanity check:

```bash
./scripts/sim_urban_point_to_point_gui.sh
```

If GUI startup fails, first check Docker display permissions and see
`troubleshooting.md`.
