# Approved Commands

Run commands from the repository root through the dev container. The container
workflow is the only supported build, test, quality, and simulation workflow for
this repository.

Use the top-level wrapper scripts for common workflows:

```bash
./scripts/bootstrap.sh
./scripts/build.sh
./scripts/test.sh
./scripts/sim_cooperative_traffic_urban_gui.sh
./scripts/sim_cooperative_traffic_urban_headless.sh
./scripts/sim_urban_point_to_point_gui.sh
./scripts/sim_urban_point_to_point_headless.sh
./scripts/sim_urban_point_to_point_lidar_gui.sh
./scripts/sim_urban_point_to_point_lidar_headless.sh
./scripts/sim_urban_point_to_point_gnss_gui.sh
./scripts/sim_urban_point_to_point_gnss_headless.sh
./scripts/sim_urban_return_home_gui.sh
./scripts/sim_urban_return_home_headless.sh
./scripts/sim_urban_return_home_lidar_gui.sh
./scripts/sim_urban_return_home_lidar_headless.sh
./scripts/sim_environment_demo.sh
./scripts/stop_sim.sh
```

These wrappers start the dev container with the current UID/GID so generated and
formatted files remain owned by the invoking user. Every `sim_*.sh` wrapper runs
the same cleanup as `./scripts/stop_sim.sh` before its run and again when the
run ends, however it ends; `stop_sim.sh` stops every container of this
repository that runs a simulation target and every simulation process on the
host, and touches nothing else. Before every run the wrappers also delete
simulation logs older than a week (`./scripts/prune_sim_logs.sh`: entries of
`log/`, run directories, PX4 flight logs; `log/tools` and any entry holding a
`.keep` file stay; `--dry-run` previews, `DRONE_GAZEBO_PRUNE_LOGS=false`
disables). `./scripts/dev_shell.sh`
remains available when you need an interactive container shell. Inside that
shell, use these targets:

Every development container requires and receives the NVIDIA runtime. The
container wrapper fails before starting if the host NVIDIA runtime is not
available, so CUDA runtime failures are not deferred to ROS nodes or tests.

```bash
make build
make test
make test-scripts
make quality
make format
make sim-cooperative-traffic-urban-gui
make sim-cooperative-traffic-urban-headless
make sim-urban-point-to-point-gui
make sim-urban-point-to-point-headless
ENVIRONMENT_DEMO_ID=urban_circuit_practice_01 make sim-environment-demo
```

The point-to-point mission visits sequential waypoints. Its scenario owns the
default sequence; override it with `MISSION_GOALS_XYZ_M` using
`x,y,z;x,y,z;...` syntax. Each waypoint is terminal and the mission succeeds
only after the vehicle settles at the last one. A single-destination mission
uses the same parameter with one `x,y,z` triple.

Build and run the isolated CUDA MPPI benchmark:

```bash
make mppi-benchmark \
  MPPI_BENCHMARK_ARGS="--scenario urban_blocks --rollouts 8192 --steps 80"
```

The benchmark target is opt-in and does not add CUDA to the normal ROS runtime
targets. It requires the NVIDIA container runtime; `scripts/container_run.sh`
passes the host GPU through automatically when that runtime is available.

The shared container entrypoint sources the supported ROS 2 and PX4 message
workspaces automatically before running any command. Do not manually source ROS
or `px4_msgs` setup files for the normal workflow. For a custom image or
external dependency checkout, override `ROS_SETUP_FILE` or `PX4_MSGS_SETUP_FILE`
instead of editing the scripts.

Build the ROS package:

```bash
./scripts/build.sh
```

Run unit tests:

```bash
./scripts/test.sh
```

Run script-level tests inside an interactive container shell:

```bash
make test-scripts
```

Run the non-mutating C++ quality checks inside an interactive container shell:

```bash
make quality
```

Format only changed C++ files inside an interactive container shell:

```bash
make format
```

Run the GUI simulation:

```bash
./scripts/sim_urban_point_to_point_gui.sh
```

Simulation runs use no static map by default. Set `ENABLE_STATIC_MAP=true`
explicitly when a static-map run is required.
