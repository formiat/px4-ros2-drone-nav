# Contributing

All C++ development must follow `docs/cpp_best_practices.md`.

Rust has priority over C++ (the owner's direction of 2026-12-23,
`docs/roadmap.md`, item 56): new code is written in Rust wherever Rust
serves it better, and C++ keeps what has to stay in it (what is bound to the
official PX4 and ROS libraries, the CUDA kernels). The Rust packages are
held by the gate: `cargo fmt`, clippy with every warning an error, their
tests, the lock files under git.

## C++ Workflow Decision Tree

1. Prefer repository-approved commands from `docs/commands.md`, this file, `Makefile`,
   scripts, and CI configuration.
2. The default and only supported workflow is the container workflow. Use
   `./scripts/build.sh`, `./scripts/test.sh`,
   `./scripts/sim_urban_point_to_point_headless.sh`, and
   `./scripts/sim_urban_point_to_point_gui.sh` for common workflows. Start `./scripts/dev_shell.sh`
   only when an interactive container shell is needed; inside the container use
   `make build`, `make test`, `make test-scripts`, `make quality`,
   `make sim-urban-point-to-point-headless`, and
   `make sim-urban-point-to-point-gui`.
3. This repository is a ROS 2 workspace. Use `colcon` as the approved build
   entry point. Do not invent a top-level direct CMake workflow unless the
   repository later adds one explicitly.
4. If CMake presets are added in the future, prefer
   `cmake --preset <name>` and `cmake --build --preset <name>` for the scope
   they cover. Until then, use the documented `colcon` commands.
5. Reuse existing build directories and compile databases when they are valid.
   The container workflow uses `build/`, `install/`, and `log/`. Do not delete
   or recreate build directories unless the failure mode requires it.
6. Prefer tests through the documented Make targets:

   ```bash
   make test
   ```

   Inside the container, use:

   ```bash
   ctest --test-dir build/drone_city_nav --output-on-failure
   ```

   If the build directory does not exist, build first with the documented
   `colcon build` command.
   For Python helper scripts, run:

   ```bash
   make test-scripts
   ```

7. Do not run mutating formatters across the whole repository. Format changed
   C++ files only:

   ```bash
   make format
   ```

8. Reviewer checks must be non-mutating. Use:

   ```bash
   make quality
   ```

   This runs dry-run formatting, scoped `clang-tidy` when a compile database is
   available, the approved build command, and `ctest`.
9. Use `--all` only for an explicit whole-project audit. The default policy is
   changed-file scope so routine reviews do not create broad formatting churn.
10. If a command or tool choice is ambiguous, do not guess. Record the skipped
   check and the reason in the review or task notes.

## Before A Commit

Every commit is made with the whole gate green (specification A5):

```bash
./tools/gates.sh                 # detached; returns at once
cat log/tools/gate_flag.txt      # "X=0" is green; output in log/tools/gate_all.log
cat log/tools/gate_tree.txt      # the tree it judged: ./tools/tree_hash.sh prints the tree that stands
```

It runs `make format`, `make build`, `make test`, `make test-scripts` and
`make quality` in the container, in that order. Do not edit tracked files
while it runs. Then confirm `git status --short` holds only what was meant
and commit. A change to the estimators, the obstacle memory or the planner's
input path also runs `./tools/gates.sh --replay` after the whole gate: the
stack replayed on the kept bags of both sensor sets, its poses within 0.05 m
at p95 of the recorded flight's ([docs/testing.md](docs/testing.md), "Replay
Of The Whole Stack"; the owner's decision of 2026-11-05).

- Code, comments, documents and commit messages are in English, with the
  field's standard terms (UAV, SLAM, VIO, LIO, MSCKF, GNSS-denied, D* Lite,
  MPPI).
- A production source (C++, CUDA, Python, shell, the launch files among them)
  holds at most 1000 non-blank lines, a test source 1500
  (`scripts/tests/test_cpp_source_size_contract.py`). From 90 percent of its
  limit a file is in the band: the test names it, and from there the file
  may only shrink or be split, never grow. A file that reaches its limit, or
  that needs a change while in the band, is refactored by theme at once, in
  its own commit, to under the band; lines are never joined, comments never
  cut and arguments never compressed to fit the count (the owner's rule of
  2026-11-02: squeezing by a few lines is what the band forbids).
- A change of behaviour comes with its test: C++ in `drone_city_nav/tests`,
  scripts and contracts in `scripts/tests`
  ([`docs/testing.md`](docs/testing.md)). No production code exists for a
  test alone.
- A change of anything a flight could feel (navigation, estimation, control,
  the simulation runner, the models, the configuration) is flown before it is
  called done; see below. A change of the launch scripts is followed by one
  real flight at once: a contract test does not start a simulator.

## Continuous Integration

`.github/workflows/ci.yml` runs on every push and pull request
([`docs/testing.md`](docs/testing.md), "Continuous Integration"): on
x86-64 the dev image, the format of every tracked C++ file, the build, the
unit tests (but the two that need a CUDA device), the script tests, and
clang-tidy and cppcheck on the C++ files the push or the pull request
changes; on arm64 the onboard image and the package without the simulator,
with its unit tests. It does not replace the gate above: the replay of the
kept bags and every flight stay on the workstation, and a change is accepted
by them, not by CI.

## Flying

A flight is one simulation run of a scenario, started from the host:

```bash
./scripts/stop_sim.sh
DRONE_GAZEBO_RUN_ID=r1100 ./scripts/dev_shell.sh make sim-urban-point-to-point-headless
./scripts/stop_sim.sh
```

The default is the stereo set without GNSS in the dark location with the
carried light; `CAMERA_PROFILE=none NAVIGATION_SENSOR_PROFILE=lidar` flies
the 3D lidar. The scenarios and their make targets are in
[`docs/scenarios.md`](docs/scenarios.md), the switches in
[`docs/configuration.md`](docs/configuration.md). The run's artifacts land
in `log/runs/<run>/`; the target ends with the mission check, whose lines
(`OK`, `NOTE`, `FAIL`) are the flight's result.

The rules of a flight (specification A2 to A4, A8):

- strictly one at a time, `./scripts/stop_sim.sh` before and after each, also
  after an interrupted one;
- never beside foreign load on the host; foreign processes are left alone,
  the flight waits;
- no edit of the tracked tree while a flight runs: the run's manifest binds
  the commit;
- no cooperative flights until roadmap item 15 closes;
- `SMOKE_DURATION_S` is the harness's wall-clock window only (600 to 900 s
  for an ordinary flight); a return home is tested with a short battery, not
  by waiting an hour.

`tools/series2.sh` keeps these rules by itself and is the ordinary way to
fly. When another task may load the host while a flight flies,
`tools/fly_until_valid.sh` (and `tools/record_until_pass.sh` for a recorded
flight) wraps it: a flight the load slows under the verdict's floor is
stopped at once and flown again when the host is quiet, and a void one is
flown again; the foreign processes are left alone. Everything the flights
are launched and read with is in [`tools/README.md`](tools/README.md).

## Accepting A Change

A change is accepted by a series on one commit (specification A1):

```bash
./tools/series2.sh r1100 r1101 r1102 r1103 r1104           # stereo set
./tools/series2.sh --lidar r1105 r1106 r1107 r1108 r1109   # 3D lidar, the flag first
```

Five flights on the stereo set, then five on the 3D lidar, both without
GNSS, each inspected before the next (`./tools/mxs.sh r1100`). A commit
between flights restarts the series. A change that touches a scenario of
its own (a return home, a light failure) also flies that scenario:
`TARGET=sim-urban-light-lost-headless ./tools/series2.sh r1110`. The series
table is written to `log/tools/journal/series_<commit>_<profile>.txt`.

What is flown after a fix is specification A14: what the change acts on,
then the five and five, and nothing else. `./tools/fix_series.sh FIRST` flies
the five and five; `./tools/fix_series.sh FIRST bodies` the eighteen meetings
with a walking body before them (a change to the warm bodies' code),
`tunnels` the finals world on the lidar (the lidar-inertial estimator's
unobserved axis), `open-sky` and `signal` R8's flights; `-n` prints the chain
and flies nothing. The cave, the finals world and the open sky are not flown
after a change that does not touch their code; the whole set
(`./tools/fix_series.sh FIRST release`, forty-three flights: no cave and no
finals world on the stereo set, three flights a group in them on the lidar)
is flown once before a release, and a repair found in it does not begin it
again. A commit of documents, tools, tests or the mission check
does not restart a series.

**What a flight must show** (specification R1 to R4;
[`docs/testing.md`](docs/testing.md) has every line of the check):

| Requirement | Figure |
|---|---|
| The vehicle never crashes | no crash event and no contact with any surface; the one exception is a landing on the ground or a floor (A9) |
| The vehicle reaches its goal in truth | the true position inside the 2.0 m capture radius at every goal acknowledgement |
| Mean flight speed, simulation clock | above 1.2 m/s on the stereo set, above 2.4 m/s on the 3D lidar |

Nothing else fails a flight; every other measurement is a note. A scenario
that is meant to end otherwise (a return home, a landing with the light
lost) states its own result in [`docs/scenarios.md`](docs/scenarios.md).

**Whether a flight counts** (specification A6, A7) is decided by
measurement: the simulator's real-time factor at the median is at least 0.82
on the stereo set or 0.97 on the 3D lidar of the factor the run asked for,
the resource sampler's record has no gap of 2 s or more, and the estimator's
poses reached the autopilot no older than 300 ms at the 95th percentile.
`python3 tools/host_verdict.py r1100` prints `HOST valid` or `HOST VOID`; the
series appends it to the table. A void flight is flown again and a crash in
it is not a defect.

**A slowed flight** (`REAL_TIME_FACTOR=0.5 ./tools/series2.sh r1100`) slows
the simulator and the onboard loop together (specification K24, K25). It
lightens the host, which is what a recording or a heavy configuration needs,
and it flies the vehicle with a faster computer than it has: a change is
accepted at a factor of 1.0, and a slowed flight's figures are compared with
flights at the same factor only. A recorded flight
(`tools/record_flight.sh`, a factor of 0.6) that the verdict counts is a
flight like any other (A11); its video is the whole flight.

**A failure in a flight that counts** is repaired with its measured cause,
and the series is flown again from its first flight (R5). Read the flight
first: `tools/mx_inspect.py`, `tools/crash_context.py`,
`tools/body_truth_clearance.py`. A defect met on the way is repaired at
once; the register takes only what is (a) very hard, (b) in need of a deep
rework, or (c) in need of the owner's decision, and the entry says which.

## What A Change Records

| Where | What |
|---|---|
| [`docs/specification.md`](docs/specification.md) | a requirement, invariant, acceptance condition or key number added or changed: the entry and a change-log line with the justification, in the same commit |
| [`docs/technical_debt.md`](docs/technical_debt.md) | a defect found and set aside, with its class and the runs that show it; an entry repaired is removed |
| [`docs/roadmap.md`](docs/roadmap.md) | the status of the item worked on, with the commit and the runs of its acceptance |
| the document of the area under `docs/` | behaviour, parameters and figures that changed |
| `CHANGELOG.md` | releases only |

A run cited as evidence is cited by its name (`r1100`) and commit. Logs are
pruned after a week (`scripts/prune_sim_logs.sh`, before every flight):
anything that has to outlive it — a series table, a journal, a recording, a
run a document cites — goes into a directory with a `.keep` file at its top
(`log/tools/journal/`, `log/tools/diagnostics/`); a loose file cannot be
kept. The same holds for the host's heavy data directory
(`DRONE_GAZEBO_HEAVY_DATA_DIR`; [tools/README.md](tools/README.md)).

## Releases

Code releases are annotated tags `vMAJOR.MINOR.PATCH` on `main`; environment
assets keep their own `environment-assets-*` tags. The procedure, in order
and with every place the version is written, is
[`docs/release_process.md`](docs/release_process.md): the code final, the
acceptance series flown on it (five stereo and five lidar flights through
`tools/fly_until_valid.sh`, the table kept under `log/tools/release_vXYZ/`),
one release commit (`package.xml`, `CHANGELOG.md`, the README's current
release, the roadmap's shipped items) read by `tools/release_check.sh X.Y.Z`
and the full gate, then the tag, the push and the GitHub release page with
the changelog entry as its text — the last three on the owner's word.

Every flight's runtime manifest records the package version and
`git describe`, so a run is attributable to a release by name.

## Scope Rules

- The requirements, invariants, acceptance conditions and key numbers are in
  [`docs/specification.md`](docs/specification.md); a change to one of them is
  logged there with its justification in the same commit.

- Keep production C++ in `drone_city_nav/include` and `drone_city_nav/src`.
- Keep tests in `drone_city_nav/tests`.
- Keep generated files, build outputs, logs, bags, and simulator runtime data
  out of version control.
- Treat `external/` as a local dependency checkout area, not project source.
- Keep planner obstacle inputs raw. The no-static planner consumes one immutable
  revisioned 3D raw-obstacle snapshot and derives a sparse occupied-distance cache
  for soft queries; exact raw occupancy remains the hard validator. The matching
  `/drone_city_nav/raw_obstacle_snapshot_3d` and cumulative dirty chunks provide
  activation provenance. Visualization grids must not be connected back to
  planner inputs.
