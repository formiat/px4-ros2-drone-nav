#!/usr/bin/env python3
"""The CI jobs (roadmap item 46): pinned, read-only, and running the workstation's own targets."""

from __future__ import annotations

import json
import re
import unittest
from pathlib import Path

import yaml

REPOSITORY = Path(__file__).resolve().parents[2]
WORKFLOW = REPOSITORY / ".github" / "workflows" / "ci.yml"
MAKEFILE = REPOSITORY / "Makefile"


class CiWorkflowTest(unittest.TestCase):
    def setUp(self) -> None:
        self.text = WORKFLOW.read_text(encoding="utf-8")
        self.workflow = yaml.safe_load(self.text)

    def test_every_action_is_pinned_by_its_commit(self) -> None:
        uses = re.findall(r"^\s*-?\s*uses:\s*(\S+)", self.text, flags=re.MULTILINE)
        self.assertTrue(uses)
        for action in uses:
            with self.subTest(action=action):
                self.assertRegex(action, r"^[\w.-]+/[\w.-]+@[0-9a-f]{40}$")

    def test_the_jobs_read_the_repository_and_nothing_more(self) -> None:
        self.assertEqual({"contents": "read"}, self.workflow["permissions"])
        self.assertNotIn("secrets.", self.text)
        for name, job in self.workflow["jobs"].items():
            with self.subTest(job=name):
                self.assertNotIn("permissions", job)

    def test_the_jobs_run_on_push_and_pull_request_one_run_a_branch(self) -> None:
        # PyYAML reads the key "on" as the boolean true.
        triggers = self.workflow.get("on", self.workflow.get(True))
        self.assertEqual({"push", "pull_request"}, set(triggers))
        # Every branch's push runs; a storage release's tag (no code) does not, a code release's does.
        self.assertEqual(["**"], triggers["push"]["branches"])
        self.assertEqual(["replay-bags-*", "environment-assets-*"], triggers["push"]["tags-ignore"])
        self.assertTrue(self.workflow["concurrency"]["cancel-in-progress"])
        self.assertIn("github.ref", self.workflow["concurrency"]["group"])

    def test_the_x86_64_job_runs_the_gates_targets_and_the_arm64_job_the_onboard_build(self) -> None:
        targets = set(re.findall(r"^\.PHONY:\s*(\S+)", MAKEFILE.read_text(encoding="utf-8"), re.MULTILINE))
        jobs = self.workflow["jobs"]
        self.assertEqual({"x86-64", "flight", "arm64"}, set(jobs))
        self.assertEqual("ubuntu-24.04", jobs["x86-64"]["runs-on"])
        self.assertEqual("ubuntu-24.04-arm", jobs["arm64"]["runs-on"])
        called = [target for step in jobs["x86-64"]["steps"]
                  for target in re.findall(r"make ([\w-]+)", step.get("run", ""))]
        self.assertEqual(["build", "test", "test-scripts", "quality-rust"], called)
        runs = "".join(step.get("run", "") for step in jobs["x86-64"]["steps"])
        # The Rust layer goes over the image this job has just built, not over one pulled from elsewhere.
        self.assertIn("BASE=drone-gazebo-dev:ci BUILDX_BUILDER=default ./scripts/build_dev_rust_image.sh", runs)
        # The format of the whole tree, the quality checks scoped by the push's or the pull request's base.
        self.assertIn("./scripts/check_cpp_quality.sh --all --format --no-build --no-test", runs)
        self.assertIn('--env QUALITY_BASE="$BASE"', runs)
        self.assertIn("./scripts/check_cpp_quality.sh --tidy --cppcheck", runs)
        # git reads the checkout whoever runs the step (under act, root).
        self.assertEqual(5, runs.count("git config --global --add safe.directory /workspace"))
        quality = (REPOSITORY / "scripts" / "check_cpp_quality.sh").read_text(encoding="utf-8")
        self.assertIn('echo "FAIL: git cannot read the repository at $(pwd)" >&2', quality)
        self.assertEqual(0, jobs["x86-64"]["steps"][0]["with"]["fetch-depth"])
        # The two unit tests that need a CUDA device, and no others, are left out on a runner without one.
        self.assertIn(
            'make test CTEST_EXCLUDE="^mppi_control_sequence_test_current|^mppi_engine_parity_test"', runs
        )
        self.assertIn("$(if $(CTEST_EXCLUDE),--exclude-regex '$(CTEST_EXCLUDE)')",
                      MAKEFILE.read_text(encoding="utf-8"))
        for target in called:
            with self.subTest(target=target):
                self.assertIn(target, targets)
        arm64 = [step.get("run", "") for step in jobs["arm64"]["steps"]]
        self.assertIn("tools/onboard_image.sh --arm64", arm64)
        # A mirror's failure during the image's build is tried again; the tests are not.
        retried = [run for run in arm64 if "for attempt in 1 2 3" in run]
        self.assertEqual(1, len(retried))
        self.assertIn("tools/onboard_image.sh --arm64 --image-only && exit 0", retried[0])
        for name, job in jobs.items():
            with self.subTest(job=name):
                runs = [step.get("run", "") for step in job["steps"]]
                self.assertIn("./scripts/setup_px4_ros2_interface_lib.sh", runs)
                self.assertLessEqual(job["timeout-minutes"], 360)

    def test_the_x86_64_job_replays_the_kept_records_without_a_gpu(self) -> None:
        steps = self.workflow["jobs"]["x86-64"]["steps"]
        runs = [step.get("run", "") for step in steps]
        # The records come from the cache or from their release, and their digests are checked either way.
        cache = next(step for step in steps if step.get("id") == "replay-records")
        self.assertEqual("log/tools/replay/regression", cache["with"]["path"])
        self.assertIn("hashFiles('tools/replay_bags_manifest.json')", cache["with"]["key"])
        fetch = next(step for step in steps if "replay_bags.py fetch" in step.get("run", ""))
        self.assertEqual("steps.replay-records.outputs.cache-hit != 'true'", fetch["if"])
        self.assertIn("python3 tools/replay_bags.py verify --dir log/tools/replay/regression", runs)
        # Every record the manifest names is replayed, after the build and the checks, at its measured rate.
        manifest = json.loads((REPOSITORY / "tools/replay_bags_manifest.json").read_text(encoding="utf-8"))
        replays = [run for run in runs if run.startswith("./tools/replay_without_gpu.sh ")]
        self.assertEqual(
            ["./tools/replay_without_gpu.sh log/tools/replay/regression/r2918 1.0",
             "./tools/replay_without_gpu.sh log/tools/replay/regression/r4868 0.25"], replays)
        self.assertEqual({record["run"] for record in manifest["records"]},
                         {run.split("/")[-1].split()[0] for run in replays})
        self.assertLess(max(index for index, run in enumerate(runs) if "make " in run), runs.index(replays[0]))
        # The replay runs with no GPU and fails on a rejected execution input as on a pose out of K62's bound.
        script = (REPOSITORY / "tools/replay_without_gpu.sh").read_text(encoding="utf-8")
        self.assertIn("--env MPPI_ENGINE=cpu", script)
        self.assertNotIn("--gpus", script)
        replay = (REPOSITORY / "tools/replay_stack.sh").read_text(encoding="utf-8")
        self.assertIn('[[ -n "${MPPI_ENGINE:-}" ]] && args+=("mppi_engine:=${MPPI_ENGINE}")', replay)
        self.assertIn("grep -q 'FINITE_EXECUTION_INPUT rejected=true'", replay)

    def test_the_flight_job_flies_one_short_flight_without_a_gpu_on_a_push_to_main(self) -> None:
        job = self.workflow["jobs"]["flight"]
        self.assertEqual("github.event_name == 'push' && github.ref == 'refs/heads/main'", job["if"])
        self.assertEqual("ubuntu-24.04", job["runs-on"])
        runs = [step.get("run", "") for step in job["steps"]]
        # The autopilot is cloned and built before the workspace, the location's assets fetched before the flight.
        order = [next(index for index, run in enumerate(runs) if text in run) for text in (
            "./scripts/setup_px4_autopilot.sh", "make -C /workspace/external/PX4-Autopilot px4_sitl", "make build",
            "scripts/prepare_environment_simulation.py --environment urban_circuit_practice_01",
            './tools/flight_without_gpu.sh "r${start}" 0.2')]
        self.assertEqual(sorted(order), order)
        # The image comes from the x86-64 job's layer cache, which this job does not write.
        image = next(step for step in job["steps"] if step.get("name") == "The dev image")
        self.assertEqual("type=gha,scope=dev", image["with"]["cache-from"])
        self.assertNotIn("cache-to", image["with"])
        # The flight's step is bounded, and its records are kept whatever it ends in.
        flight = next(step for step in job["steps"] if step.get("name") == "The flight")
        # Eight starts and a margin: a void start is stopped at its first records, about three minutes in, and a
        # flight that passes takes about five.
        self.assertEqual(36, flight["timeout-minutes"])
        self.assertEqual(90, job["timeout-minutes"])
        # A void start (specification A18) is started again, eight starts at most; a failure ends the job at once.
        self.assertEqual(["for start in 1 2 3 4 5 6 7 8; do",
                          '  ./tools/flight_without_gpu.sh "r${start}" 0.2 && exit 0', "  [[ $? -eq 2 ]] || exit 1",
                          "done", "exit 1"], flight["run"].strip().split("\n"))
        records = next(step for step in job["steps"] if step.get("name") == "The flight's records")
        self.assertEqual("always()", records["if"])
        self.assertIn("log/tools/run_r[1-8].log", records["with"]["path"])
        # The records that say why a flight was void: the autopilot's level and the estimate beside the truth.
        self.assertIn("log/runs/r[1-8]/px4_attitude.csv", records["with"]["path"])
        # The flight has no GPU: the CPU engine, the lidar set, and a verdict by R1 and R2 alone.
        tool = (REPOSITORY / "tools/flight_without_gpu.sh").read_text(encoding="utf-8")
        self.assertIn("--env MPPI_ENGINE=cpu --env MPPI_ROLLOUTS=256", tool)
        self.assertIn("--env CAMERA_PROFILE=none --env NAVIGATION_SENSOR_PROFILE=lidar", tool)
        self.assertNotIn("--gpus", tool)
        for line in ("OK: no crash was reported", "OK: mission monitor verifies complete flight",
                     "from the goal at its acknowledgement", "OK: the vehicle landed and disarmed"):
            self.assertIn(line, tool)
        # A start without the autopilot's level is told by the mission check's own measure, read on the standard
        # library alone (a runner's Python has no more), and stopped there.
        self.assertIn('"scripts/autopilot_rest_level.py"', tool)
        self.assertIn("check.autopilot_tilt_off_truth_at_rest_deg(run)", tool)
        level = (REPOSITORY / "scripts/autopilot_rest_level.py").read_text(encoding="utf-8")
        self.assertEqual({"__future__", "csv", "math", "pathlib"},
                         set(re.findall(r"^(?:from|import) ([\w.]+)", level, flags=re.MULTILINE)))
        # A void flight is told from a failed one by the script's status.
        self.assertIn("echo \"FLIGHT VOID\"\n  exit 2", tool)

    def test_a_release_reads_the_ci_run_of_its_commit(self) -> None:
        # Three runs stood red on GitHub from 2026-11-25 to 2026-11-28 unread: the release's check reads the run of
        # the commit it stands on, and the procedure reads it before the acceptance series is flown.
        check = (REPOSITORY / "tools/release_check.sh").read_text(encoding="utf-8")
        self.assertIn('gh run list --workflow CI --commit "$(git rev-parse HEAD)"', check)
        self.assertIn('expect "the CI run of HEAD on GitHub ended in success" ci_green', check)
        self.assertIn('expect "the last gate is green (log/tools/gate_flag.txt reads X=0)" gate_green', check)
        # A flag left by an earlier gate satisfied the check on a tree no gate had seen: the gate writes the tree it
        # judged before its flag, and the check compares it with the tree that stands.
        self.assertIn('expect "the last gate judged the tree that stands (log/tools/gate_tree.txt)" gate_on_this_tree',
                      check)
        gate = (REPOSITORY / "tools/gates.sh").read_text(encoding="utf-8")
        # Every way of the gate (the replay, the documents refused, the documents, the whole) leaves its verdict so.
        self.assertEqual(4, gate.count("log/tools/gate_flag.tmp\n") + gate.count("log/tools/gate_flag.tmp; "))
        self.assertIn("./tools/tree_hash.sh > log/tools/gate_tree.txt; mv log/tools/gate_flag.tmp "
                      "log/tools/gate_flag.txt", gate)
        self.assertNotIn("> /workspace/log/tools/gate_flag.txt", gate)
        process = (REPOSITORY / "docs/release_process.md").read_text(encoding="utf-8")
        self.assertIn('gh run list --workflow CI --commit "$(git rev-parse HEAD)"', process)
        self.assertIn("./tools/gates.sh --replay", process)


if __name__ == "__main__":
    unittest.main()
