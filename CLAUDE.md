# Development Instructions

All development work in this repository must follow the code requirements and
guidelines described in [docs/cpp_best_practices.md](docs/cpp_best_practices.md).

Rust has priority over C++ (the owner's direction of 2026-12-23,
[docs/roadmap.md](docs/roadmap.md), item 56): what is new is written in Rust
wherever Rust serves it better; C++ keeps what has to stay in it (what is
bound to the official PX4 and ROS libraries, the CUDA kernels); what exists
is rewritten along with the work on it or as a part of a goal, a process at
a time. A neural network is added only where the owner has allowed or asked
for it (roadmap item 50).

Use the repository-approved workflow documented in [README.md](README.md),
[docs/commands.md](docs/commands.md) and [CONTRIBUTING.md](CONTRIBUTING.md). This is a ROS 2 workspace; prefer `colcon`
through the provided `Makefile` and scripts, not ad-hoc top-level CMake
commands.

Use only the container workflow for build, test, quality checks, and simulation.
Use `./scripts/build.sh`, `./scripts/test.sh`,
`./scripts/sim_urban_point_to_point_headless.sh`, and
`./scripts/sim_urban_point_to_point_gui.sh` for common workflows. Start `./scripts/dev_shell.sh`
only when an interactive container shell is needed; inside the container, use
`make build`, `make test`, `make test-scripts`, `make quality`,
`make sim-urban-point-to-point-headless`, and
`make sim-urban-point-to-point-gui`. Do not run workspace-writing scripts
as root unless doing intentional maintenance with `ALLOW_ROOT_WORKSPACE_WRITE=1`.

Before committing after file changes:

1. Format changed C++ files with `make format`.
2. Run `make quality`.
3. Commit the completed file changes.

The whole gate is `./tools/gates.sh` (format, build, unit tests, script
tests, quality; `X=0` in `log/tools/gate_flag.txt`). A commit that changes
Markdown files alone needs only `./tools/gates.sh --docs` (the script tests,
which read the documents).

Keep code comments and repository documentation in English.

A production source holds at most 1000 non-blank lines, a test 1500, and from
90 percent of the limit it may only shrink or be split: a file at its limit is
refactored by theme at once, in its own commit, never squeezed to fit
(CONTRIBUTING, "Before A Commit").

A release is cut by [docs/release_process.md](docs/release_process.md), on the
owner's word and in its order; `tools/release_check.sh X.Y.Z` reads every place the
version lives before the release commit.

An agent working here follows [docs/autonomous_development.md](docs/autonomous_development.md):
the goal file, the registers, the flight rules, the reports, and what is the
owner's alone. The brief of an unattended session is written by
[docs/goal_writing.md](docs/goal_writing.md).

After a fix the flights are those of specification A14 and no more
(`tools/fix_series.sh`): what the change acts on, then Urban five and five.
The cave, the finals world and the open sky are not flown after every fix;
the whole set is flown once before a release, on the owner's word, and a
repair found in it is followed by that fix's flights, never by the set again.

Logs are pruned after a week (`scripts/prune_sim_logs.sh`: `log/`,
`log/runs/`, `log/tools/` and the PX4 logs), before every simulation run.
Anything worth more than a week — a recording, a journal, a series table, a
run cited as evidence — goes into a directory that holds a `.keep` file at
its top, which is never deleted; a loose file cannot be kept
([tools/README.md](tools/README.md)). The heavy data directory outside the
repository (the host names it in `DRONE_GAZEBO_HEAVY_DATA_DIR`) is pruned by
the same rule: a bag or a record moved there gets a
`.keep` in its own directory when it is worth more than a week.

A script that a tracked document cites lives under git in `tools/` (C++ built
against the package in `drone_city_nav/tools/`) with a line in
[tools/README.md](tools/README.md), never in `log/`: a figure in a document
has to be reproducible from the repository. `log/tools/` holds drafts, data
and what the tools write.

The project's requirements, navigation invariants, acceptance conditions and
the numbers the work relies on are in [docs/specification.md](docs/specification.md),
each marked as set by the owner or by an agent. Read it before planning work
on navigation, acceptance or a roadmap item; a change to any of its entries
is recorded in its change log in the same commit, with the justification,
and reported to the owner.
