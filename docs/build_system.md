# Build System

The approved build system entry point is `colcon`, not direct top-level CMake.
The C++ package itself uses modern target-based CMake in
`drone_city_nav/CMakeLists.txt`.

Production navigation services are compile-time separated from ROS composition:

```text
drone_city_nav_production_mppi_component  (src/runtime/ros)
  -> drone_city_nav_mppi_runtime          (src/runtime)
  -> drone_city_nav_route_runtime         (src/planning, trajectory, execution)
  -> drone_city_nav_world_runtime         (src/world)
```

These package-private libraries have independent build-only include roots. The
world, route, and MPPI runtimes are ROS-free; the component contains the ROS
capture/apply/publish adapters and does not link the compatibility core umbrella.
Header-graph and manifest tests enforce the boundary rather than relying only on
declared `target_link_libraries` edges. See
[`docs/architecture.md`](architecture.md#compile-time-runtime-boundaries).

Do not introduce an ad-hoc build directory when an existing `build/` directory
and compile database are already available. The normal build
commands keep the build out of the source package and export a compile database
for tooling.

## Dependencies

Project dependencies are managed through:

- ROS 2 and Gazebo system packages in `docker/Dockerfile`.
- `px4_msgs` built into `/opt/px4_msgs_ws` by the dev image.
- PX4 Autopilot cloned by `scripts/setup_px4_autopilot.sh` into `external/`
  and built there as `px4_sitl` inside the dev container; the 3D-lidar
  profile launches that binary directly. `scripts/bootstrap.sh` does both.

The wrapper scripts source `/opt/ros/${ROS_DISTRO}/setup.bash` and
`/opt/px4_msgs_ws/install/setup.bash` inside the container before invoking
`make`, `colcon`, or simulation commands.

Do not vendor new dependencies without documenting why they cannot be provided
by ROS, system packages, or a clearly pinned external checkout.

## Formatting And Static Analysis

Formatting uses the repository `.clang-format`. Do not run mutating
`clang-format -i` over the whole repository. Use `make format`, or pass `--all`
to `./scripts/format_cpp_changed.sh` only when intentionally normalizing the
project in the active environment.

Reviewer checks should be non-mutating:

```bash
make quality
```

`clang-tidy` is only run when a compile database is available. If the database
or a tool is missing, the check script reports an explicit skipped check with a
reason.
