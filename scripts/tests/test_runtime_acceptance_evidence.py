#!/usr/bin/env python3
"""Tests for reproducible runtime manifests and exact raw-volume capture."""

from __future__ import annotations

import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace


SCRIPTS = Path(__file__).resolve().parents[1]
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import capture_raw_snapshot_3d as capture  # noqa: E402
import headless_runtime_evidence as evidence  # noqa: E402
import runtime_manifest  # noqa: E402
import validate_drone_nav_headless as validator  # noqa: E402


RUNNER = SCRIPTS / "run_drone_nav_sim.sh"
RUNTIME_HELPER = SCRIPTS / "multi_vehicle_sim_runtime.sh"
EVIDENCE_RUNTIME = SCRIPTS / "runtime_evidence_runtime.sh"
CONTAINER_RUNNER = SCRIPTS / "container_run.sh"


def words_with_bits(*indices: int) -> list[int]:
    words = [0] * 64
    for index in indices:
        words[index // 64] |= 1 << (index % 64)
    return words


def local_bit(x: int, y: int, z: int) -> int:
    return (z * 16 + y) * 16 + x


def snapshot_message(revision: int = 7) -> SimpleNamespace:
    inside_free = local_bit(1, 1, 1)
    inside_occupied = local_bit(2, 1, 1)
    outside = local_bit(10, 10, 1)
    return SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=12, nanosec=34), frame_id="map"
        ),
        producer_instance_id=99,
        obstacle_snapshot_revision=revision,
        origin_x_m=0.0,
        origin_y_m=0.0,
        origin_z_m=0.0,
        resolution_m=1.0,
        width_cells=32,
        height_cells=32,
        depth_cells=16,
        chunk_size_cells=16,
        chunks=[
            SimpleNamespace(
                x=0,
                y=0,
                z=0,
                observed_words=words_with_bits(
                    inside_free, inside_occupied, outside
                ),
                occupied_words=words_with_bits(inside_occupied, outside),
            )
        ],
    )


class RawSnapshotCaptureTest(unittest.TestCase):
    def test_capture_masks_exact_bits_outside_the_requested_volume(self) -> None:
        document = capture.snapshot_document(
            snapshot_message(), (0.0, 0.0, 0.0, 4.0, 4.0, 4.0)
        )

        self.assertIsNotNone(document)
        assert document is not None
        self.assertEqual(document["selection"]["observed_voxel_count"], 2)
        self.assertEqual(document["selection"]["occupied_voxel_count"], 1)
        observed = [
            int(word, 16) for word in document["chunks"][0]["observed_words_hex"]
        ]
        occupied = [
            int(word, 16) for word in document["chunks"][0]["occupied_words_hex"]
        ]
        self.assertTrue(observed[local_bit(1, 1, 1) // 64])
        self.assertEqual(
            observed[local_bit(10, 10, 1) // 64]
            & (1 << (local_bit(10, 10, 1) % 64)),
            0,
        )
        self.assertTrue(
            all(
                not (occupied_word & ~observed_word)
                for observed_word, occupied_word in zip(
                    observed, occupied, strict=True
                )
            )
        )

    def test_capture_waits_for_observed_occupied_problem_geometry(self) -> None:
        message = snapshot_message()
        message.chunks[0].occupied_words = [0] * 64

        self.assertIsNone(
            capture.snapshot_document(message, (0.0, 0.0, 0.0, 4.0, 4.0, 4.0))
        )


class RuntimeManifestTest(unittest.TestCase):
    def test_raw_snapshot_update_is_atomic_and_monotonic(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            manifest_path = Path(directory) / "manifest.json"
            runtime_manifest.atomic_write_json(
                manifest_path,
                {
                    "schema": runtime_manifest.SCHEMA,
                    "raw_snapshot": {"status": "pending"},
                },
            )
            runtime_manifest.update_raw_snapshot_record(
                manifest_path, {"status": "captured", "revision": 8}
            )
            runtime_manifest.update_raw_snapshot_record(
                manifest_path, {"status": "captured", "revision": 7}
            )

            document = json.loads(manifest_path.read_text(encoding="utf-8"))
            self.assertEqual(document["raw_snapshot"]["revision"], 8)

    def test_acceptance_metrics_enforce_availability_latency_owner_and_reserve(
        self,
    ) -> None:
        log = (
            "PRODUCTION_MPPI_ROUTE3D certified_pending=true "
            "certified_reserve=sufficient reserve_available_m=20.0 "
            "reserve_required_m=19.0\n"
            "PRODUCTION_MPPI_SUMMARY ticks=1000 ownership_gap_ticks=0 "
            "post_bootstrap_route_observations=990 "
            "post_bootstrap_route_available_ticks=989 "
            "post_bootstrap_route_availability_ratio=0.998990 "
            "post_bootstrap_no_executable_route_hold_ticks=1 "
            "planner_latency_samples=12 planner_p95_ms=81.5 "
            "planner_p99_ms=92.0 planner_build_and_planning_p99_ms=101.0 "
            "deadline_misses=700 tick_total_p50_ms=22.7 tick_total_p95_ms=30.8\n"
        )
        errors: list[str] = []

        validator.validate_persistent_3d_acceptance_metrics(log, errors)

        self.assertEqual(errors, [])

    def test_acceptance_metrics_reject_a_tick_over_its_wall_time_budget(self) -> None:
        log = (
            "PRODUCTION_MPPI_ROUTE3D certified_pending=true "
            "certified_reserve=sufficient reserve_available_m=20.0 "
            "reserve_required_m=19.0\n"
            "PRODUCTION_MPPI_SUMMARY ticks=1000 ownership_gap_ticks=0 "
            "post_bootstrap_route_observations=990 "
            "post_bootstrap_route_available_ticks=989 "
            "post_bootstrap_route_availability_ratio=0.998990 "
            "post_bootstrap_no_executable_route_hold_ticks=1 "
            "planner_latency_samples=12 planner_p95_ms=81.5 "
            "planner_p99_ms=92.0 planner_build_and_planning_p99_ms=101.0 "
            "deadline_misses=940 tick_total_p50_ms=54.0 tick_total_p95_ms=78.0\n"
        )
        errors: list[str] = []

        validator.validate_persistent_3d_acceptance_metrics(log, errors)

        self.assertEqual(
            [error for error in errors if "tick wall time" in error],
            [
                "FAIL: production tick wall time stays below 30 ms at p50 and 45 ms "
                "at p95 (54.0 / 78.0 ms, 94% of 1000 ticks over the 20 ms deadline)"
            ],
        )

    def test_acceptance_metrics_reject_an_ownership_gap_and_short_reserve(self) -> None:
        log = (
            "PRODUCTION_MPPI_ROUTE3D certified_pending=true "
            "certified_reserve=insufficient reserve_available_m=10.0 "
            "reserve_required_m=20.0\n"
            "PRODUCTION_MPPI_SUMMARY ticks=100 ownership_gap_ticks=1 "
            "post_bootstrap_route_observations=80 "
            "post_bootstrap_route_available_ticks=70 "
            "post_bootstrap_route_availability_ratio=0.875 "
            "post_bootstrap_no_executable_route_hold_ticks=10 "
            "planner_latency_samples=5 planner_p95_ms=250.0 "
            "planner_p99_ms=240.0 planner_build_and_planning_p99_ms=230.0 "
            "deadline_misses=90 tick_total_p50_ms=54.0 tick_total_p95_ms=78.0\n"
        )
        errors: list[str] = []

        validator.validate_persistent_3d_acceptance_metrics(log, errors)

        self.assertGreaterEqual(len(errors), 5)

    def test_acceptance_metrics_reject_a_ratio_that_disagrees_with_ticks(self) -> None:
        log = (
            "PRODUCTION_MPPI_ROUTE3D certified_pending=true "
            "certified_reserve=terminal_exempt reserve_available_m=0.0 "
            "reserve_required_m=0.0\n"
            "PRODUCTION_MPPI_SUMMARY ownership_gap_ticks=0 "
            "post_bootstrap_route_observations=1000 "
            "post_bootstrap_route_available_ticks=980 "
            "post_bootstrap_route_availability_ratio=1.0 "
            "post_bootstrap_no_executable_route_hold_ticks=0 "
            "planner_latency_samples=2 planner_p95_ms=20.0 "
            "planner_p99_ms=25.0 planner_build_and_planning_p99_ms=30.0 "
            "ticks=1000 deadline_misses=0 tick_total_p50_ms=10.0 "
            "tick_total_p95_ms=15.0\n"
        )
        errors: list[str] = []

        validator.validate_persistent_3d_acceptance_metrics(log, errors)

        self.assertTrue(any("ratio matches" in error for error in errors))

    @staticmethod
    def _flight_log(path_m: float, duration_s: float) -> str:
        # The vehicle flies path_m along x in ten equal legs between mission
        # readiness at t = 100 s and the successful result duration_s later;
        # ticks outside that window do not count.
        lines = [
            "[mission_monitor_node-6] [INFO] [90.000000000] [mission_monitor_node]: "
            "MISSION_READINESS ready=false\n",
            "[production_mppi_node-5] [INFO] [95.000000000] [production_mppi_node]: "
            "PRODUCTION_MPPI_TICK tick=1 state_position=(-50.000,0.000,7.500)\n",
            "[mission_monitor_node-6] [INFO] [100.000000000] [mission_monitor_node]: "
            "MISSION_READINESS ready=true mission_epoch=1\n",
        ]
        for leg in range(11):
            stamp_s = 100.0 + duration_s * leg / 10.0
            x_m = path_m * leg / 10.0
            lines.append(
                f"[production_mppi_node-5] [INFO] [{stamp_s:.9f}] "
                "[production_mppi_node]: PRODUCTION_MPPI_TICK tick=2 "
                f"pose_revision=3 state_position=({x_m:.3f},0.000,7.500) "
                "state_velocity=(0.000,0.000,0.000)\n"
            )
        lines.append(
            f"[mission_monitor_node-6] [INFO] [{100.0 + duration_s:.9f}] "
            "[mission_monitor_node]: MISSION_RESULT success=true reason='none'\n"
        )
        return "".join(lines)

    def test_mean_flight_speed_divides_the_path_by_the_whole_mission_time(
        self,
    ) -> None:
        errors: list[str] = []

        validator.validate_mean_flight_speed(self._flight_log(540.0, 200.0), errors,
                                             truth_path=self._truth(1.0))

        self.assertEqual(errors, [])

    def test_mean_flight_speed_counts_holds_against_the_vehicle(self) -> None:
        errors: list[str] = []

        validator.validate_mean_flight_speed(self._flight_log(500.0, 300.0), errors,
                                             truth_path=self._truth(1.0))

        self.assertEqual(len(errors), 1)
        self.assertIn("1.667 m/s: 500.0 m in 300.0 s of simulation time", errors[0])

    def test_mean_flight_speed_is_read_on_the_simulation_clock(self) -> None:
        # A host at a real-time factor of 0.8: 300 s of the wall clock are 240 s
        # of simulation time, and 600 m in 240 s clears the lidar's 2.4 m/s
        # where 600 m in 300 s did not. The wall-clock figure is printed beside.
        errors: list[str] = []
        stdout = io.StringIO()

        with redirect_stdout(stdout):
            validator.validate_mean_flight_speed(self._flight_log(600.0, 300.0), errors,
                                                 truth_path=self._truth(0.8))

        self.assertEqual(errors, [])
        self.assertIn("2.500 m/s: 600.0 m in 240.0 s of simulation time "
                      "(2.000 m/s on the wall clock, 300.0 s)", stdout.getvalue())

    def test_mean_flight_speed_needs_the_true_pose_record(self) -> None:
        errors: list[str] = []

        validator.validate_mean_flight_speed(self._flight_log(540.0, 200.0), errors,
                                             truth_path=Path(tempfile.mkdtemp()) / "gz_pose.csv")

        self.assertEqual(len(errors), 1)
        self.assertIn("gz_pose.csv", errors[0])

    def test_mean_flight_speed_of_the_stereo_profile_answers_to_its_own_gate(
        self,
    ) -> None:
        errors: list[str] = []

        validator.validate_mean_flight_speed(
            self._flight_log(500.0, 300.0), errors, "stereo_tof", self._truth(1.0)
        )
        self.assertEqual(errors, [])

        validator.validate_mean_flight_speed(
            self._flight_log(270.0, 300.0), errors, "stereo_tof", self._truth(1.0)
        )
        self.assertEqual(len(errors), 1)
        self.assertIn("exceeds 0.93 m/s", errors[0])

    def test_mean_flight_speed_has_to_exceed_the_requirement_on_either_profile(
        self,
    ) -> None:
        # The owner's rule (R3, 2026-10-30): a flight counts down to 20 percent
        # under the target mean speed, 2.28 m/s on the lidar (the floor 1.82)
        # and 1.16 m/s on the stereo sensor set (the floor 0.93); the floor
        # itself is not enough.
        for path_m, profile, passes in ((549.0, "lidar", True), (546.0, "lidar", False),
                                        (282.0, "stereo_tof", True),
                                        (279.0, "stereo_tof", False)):
            with self.subTest(path_m=path_m, profile=profile):
                errors: list[str] = []
                validator.validate_mean_flight_speed(
                    self._flight_log(path_m, 300.0), errors, profile, self._truth(1.0)
                )
                self.assertEqual(errors == [], passes, errors)

    def test_the_open_skys_mean_speed_answers_to_r8(self) -> None:
        # R8 (the owner, 2026-10-29): 10 m/s at least on the open sky, the flight's
        # floor 20 percent under it (8 m/s); under 10 m/s a flight counts and is
        # noted against R8. The open sky is known by its world's name: the check
        # may know its scenario, and no world states a kind of space any more.
        for path_m, profile, passes in ((2700.0, "lidar", True), (2370.0, "lidar", False)):
            with self.subTest(path_m=path_m, profile=profile):
                errors: list[str] = []
                stdout = io.StringIO()
                with redirect_stdout(stdout):
                    validator.validate_mean_flight_speed(
                        self._flight_log(path_m, 300.0), errors, profile, self._truth(1.0),
                        "open_sky_baylands")
                self.assertEqual(errors == [], passes, errors)
                if passes:
                    self.assertIn("under the target 10 m/s (R8)", stdout.getvalue())

    def test_a_measured_speed_is_the_target_where_a_series_stood_under_it(self) -> None:
        # The owner's decision of 2026-11-17: the speeds measured before the
        # release are the norm. The cave on the lidar answers to 1.69 m/s (the
        # floor 1.35), the finals world on the lidar to 1.22 (0.98), the open
        # sky on the camera set alone to 1.66 (1.33), the full set with the
        # satellite signal lost to 7.54 (6.03); Urban and the other sets of
        # those worlds keep R3's and R8's targets.
        cases = (
            (420.0, "lidar", "cave_circuit_practice_01", False, True),
            (400.0, "lidar", "cave_circuit_practice_01", False, False),
            (420.0, "lidar", "urban_circuit_practice_01", False, False),
            (300.0, "lidar", "finals_prize_round_world_07", False, True),
            (290.0, "lidar", "finals_prize_round_world_07", False, False),
            (270.0, "stereo_tof", "cave_circuit_practice_01", False, False),
            (405.0, "stereo_tof", "open_sky_baylands", False, True),
            (395.0, "stereo_tof", "open_sky_baylands", False, False),
            (2370.0, "lidar", "open_sky_baylands", False, False),
            (2370.0, "lidar", "open_sky_baylands", True, True),
            (1800.0, "lidar", "open_sky_baylands", True, False),
        )
        for path_m, profile, world, faulted, passes in cases:
            with self.subTest(path_m=path_m, profile=profile, world=world, faulted=faulted):
                errors: list[str] = []
                with redirect_stdout(io.StringIO()):
                    validator.validate_mean_flight_speed(
                        self._flight_log(path_m, 300.0), errors, profile, self._truth(1.0),
                        world, faulted)
                self.assertEqual(errors == [], passes, errors)

    def test_the_world_is_named_by_the_scenario(self) -> None:
        config = SCRIPTS.parent / "drone_city_nav/config"
        errors: list[str] = []
        self.assertEqual(validator.scenario_world_name(
            str(config / "open_sky_baylands_point_to_point_scenario.json"), errors), "open_sky_baylands")
        self.assertEqual(validator.scenario_world_name(
            str(config / "urban_circuit_practice_01_point_to_point_scenario.json"), errors),
            "urban_circuit_practice_01")
        self.assertEqual(validator.scenario_world_name("", errors), "")
        self.assertEqual(errors, [])
        self.assertEqual(validator.scenario_world_name(str(config / "no_such_scenario.json"), errors), "")
        self.assertEqual(len(errors), 1)

    def test_mean_flight_speed_under_the_target_is_noted_for_the_register(self) -> None:
        # 1.00 m/s on the stereo set counts (above the floor of 0.93) and is
        # noted as 13.8 percent under the target of 1.16 (R3): the series it
        # belongs to goes to the technical debt as an attempt to return.
        errors: list[str] = []
        stdout = io.StringIO()

        with redirect_stdout(stdout):
            validator.validate_mean_flight_speed(
                self._flight_log(300.0, 300.0), errors, "stereo_tof", self._truth(1.0)
            )

        self.assertEqual(errors, [])
        self.assertIn("OK: mean flight speed is 1.000 m/s", stdout.getvalue())
        self.assertIn("NOTE: mean flight speed is 13.8 % under the target 1.16 m/s (R3)",
                      stdout.getvalue())

    def test_mean_flight_speed_needs_a_successful_mission(self) -> None:
        errors: list[str] = []
        log = self._flight_log(540.0, 200.0).replace("success=true", "success=false")

        validator.validate_mean_flight_speed(log, errors, truth_path=self._truth(1.0))

        self.assertEqual(len(errors), 1)
        self.assertIn("successful result", errors[0])

    @staticmethod
    def _truth(real_time_factor: float) -> Path:
        # The true pose record: simulation time first, the reception wall time
        # last, one row a second of the wall clock from t = 80 s to 500 s.
        path = Path(tempfile.mkdtemp()) / "gz_pose.csv"
        rows = []
        for wall_s in range(80, 501):
            sim_s = (wall_s - 80) * real_time_factor
            rows.append(f"{sim_s:.3f},0,0,7.5,0,0,0,1,{wall_s:.6f}")
        path.write_text("\n".join(rows) + "\n", encoding="utf-8")
        return path

    def test_simulator_wires_per_run_manifest_capture_and_strict_gate(self) -> None:
        runner = RUNNER.read_text(encoding="utf-8")
        evidence_runtime = EVIDENCE_RUNTIME.read_text(encoding="utf-8")
        helper = RUNTIME_HELPER.read_text(encoding="utf-8")
        container = CONTAINER_RUNNER.read_text(encoding="utf-8")

        self.assertIn("runtime_evidence_runtime.sh", runner)
        self.assertIn("runtime_manifest.py", evidence_runtime)
        self.assertIn("capture_raw_snapshot_3d.py", evidence_runtime)
        self.assertIn('runs/${run_id}', evidence_runtime)
        self.assertIn('--runtime-manifest "${runtime_manifest_path}"', helper)
        self.assertIn("--require-persistent-3d-acceptance", helper)
        self.assertIn("DRONE_GAZEBO_RUN_ID", container)

    def _manifest(self, profile: str) -> Path:
        directory = Path(tempfile.mkdtemp())
        path = directory / "manifest.json"
        path.write_text(json.dumps({"effective_overrides": {"LOCALIZATION_PROFILE": profile}}),
                        encoding="utf-8")
        return path

    def test_a_factor_above_one_is_named_a_stress_flight(self) -> None:
        # Roadmap item 38 (K25): the check names the flight, before anything
        # else it reads of the manifest.
        with tempfile.TemporaryDirectory() as directory:
            manifest = Path(directory) / "manifest.json"
            manifest.write_text(json.dumps({
                "schema": "drone_city_nav_runtime_manifest_v1",
                "effective_overrides": {"REAL_TIME_FACTOR": "1.5"}}), encoding="utf-8")
            errors: list[str] = []
            output = io.StringIO()
            with redirect_stdout(output):
                validator.validate_runtime_manifest(manifest, None, False, errors)
        self.assertIn("NOTE: real-time factor 1.50 above 1 (K25): a stress flight, "
                      "counted for regression, never for the acceptance's figures",
                      output.getvalue())

    def test_a_manifest_without_a_profile_is_read_as_lidar_inertial(self) -> None:
        directory = Path(tempfile.mkdtemp())
        path = directory / "manifest.json"
        path.write_text(json.dumps({"effective_overrides": {}}), encoding="utf-8")
        errors: list[str] = []
        with redirect_stdout(io.StringIO()):
            validator.validate_localization_profile(path, "", "", errors)
        self.assertTrue(any("lidar_inertial profile" in error for error in errors))

    def test_the_visual_inertial_shadow_profile_reports_health_and_fails_nothing(
            self) -> None:
        line = ("[{stamp:.1f}] [visual_inertial_odometry_node]: VISUAL_INERTIAL_ODOMETRY "
                "healthy={healthy} tracked=150 candidates=20 used=18 gated=1 "
                "untriangulated=1 residual_sigma=0.60 weakest_velocity_sigma_mps=0.042 clones=12 "
                "speed_mps=1.50 frame_ms=36.0 imu_lag_ms=0.0 imu_gap_max_ms=12.0 "
                "imu_samples=100 frames={frames} frames_without_estimate={without} "
                "unmapped_imu=0 position=(0.00,0.00,0.00) yaw=0.000")
        flight = ("[10.0] [mission_monitor_node]: MISSION_READINESS ready=true "
                  "mission_ready=true\n"
                  "{reports}\n"
                  "[30.0] [mission_monitor_node]: MISSION_RESULT success=true\n")
        for without, expected in ((0, "OK: visual-inertial estimator health"),
                                  (3, "NOTE: visual-inertial estimate stays healthy")):
            reports = "\n".join(
                line.format(stamp=11.0 + index, healthy="true", frames=8 * index,
                            without=without if index else 0) for index in range(5))
            errors: list[str] = []
            notes: list[str] = []
            output = io.StringIO()
            with redirect_stdout(output):
                validator.validate_localization_profile(
                    self._manifest("visual_inertial_shadow"),
                    flight.format(reports=reports), "", errors, notes)
            self.assertEqual(errors, [])
            self.assertIn("visual_inertial_shadow", output.getvalue())
            self.assertIn(expected, output.getvalue() + "".join(notes))

    def test_the_visual_inertial_profile_is_proved_from_the_logs(self) -> None:
        shown = "".join(f"{name} [1,2] : {value}\n" for name, value in (
            ("EKF2_GPS_CTRL", 0), ("EKF2_MAG_TYPE", 5), ("EKF2_EV_CTRL", 11),
            ("EKF2_HGT_REF", 3)))
        flown = ("[10.0] [mission_monitor_node]: MISSION_READINESS ready=true\n"
                 "[20.0] [visual_inertial_odometry_node]: VISUAL_INERTIAL_ODOMETRY "
                 "healthy=true published_poses=250 position=(0,0,0)\n"
                 "[30.0] [mission_monitor_node]: MISSION_RESULT success=true\n")
        cases = ((flown, shown, None),
                 (flown, shown.replace("EKF2_GPS_CTRL [1,2] : 0", "EKF2_GPS_CTRL [1,2] : 7"),
                  "EKF2_GPS_CTRL"),
                 (flown + "[1.0] [simulation_heading_source_node]: up\n", shown,
                  "simulation heading source"),
                 (flown.replace("published_poses=250", "published_poses=0"), shown,
                  "publishes the estimator's odometry"))
        for ros_log, px4_log, expected in cases:
            errors: list[str] = []
            with redirect_stdout(io.StringIO()):
                validator.validate_localization_profile(
                    self._manifest("visual_inertial"), ros_log, px4_log, errors, [])
            if expected is None:
                self.assertEqual(errors, [])
            else:
                self.assertTrue(any(expected in error for error in errors), errors)

    def test_the_goal_is_reached_in_truth_or_the_flight_fails(self) -> None:
        directory = Path(tempfile.mkdtemp())
        truth = directory / "gz_pose.csv"
        truth.write_text("".join(
            f"{0.02 * index:.3f},{58.0 + 0.025 * index:.3f},24.0,12.3,1,0,0,0,"
            f"{1000.0 + 0.02 * index:.3f}\n" for index in range(200)), encoding="utf-8")
        acknowledged = ("[{at:.3f}] [production_mppi_node]: MISSION_WAYPOINT_ACKNOWLEDGED "
                        "completed_index=0 waypoint_count=1 terminal=true horizon=7 "
                        "offboard=9 goal=(63.009,23.857,12.593)\n")
        for at_s, passes in ((1003.9, True), (1000.1, False)):
            errors: list[str] = []
            with redirect_stdout(io.StringIO()):
                validator.validate_goal_reached_in_truth(
                    truth, acknowledged.format(at=at_s), errors)
            self.assertEqual(errors == [], passes, errors)
        errors = []
        with redirect_stdout(io.StringIO()):
            validator.validate_goal_reached_in_truth(truth, "", errors)
        self.assertTrue(any("names its goal" in error for error in errors))

    def test_a_goal_in_the_void_is_reached_within_the_published_uncertainty(self) -> None:
        # Roadmap item 31: the true position 3.9 m from the goal at 1000.1 s;
        # with a horizontal sigma of 1.0 m published before it (two sigma plus
        # 2 m = 4 m) the goal in the void is reached, with 0.5 m (3 m) it is
        # not, and without a published sigma the flight fails; a goal not in
        # the void is judged within the 2 m as always.
        directory = Path(tempfile.mkdtemp())
        truth = directory / "gz_pose.csv"
        truth.write_text("".join(
            f"{0.02 * index:.3f},{58.0 + 0.025 * index:.3f},24.0,12.3,1,0,0,0,"
            f"{1000.0 + 0.02 * index:.3f}\n" for index in range(200)), encoding="utf-8")
        acknowledged = ("[1000.100] [production_mppi_node]: MISSION_WAYPOINT_ACKNOWLEDGED "
                        "completed_index=1 waypoint_count=2 terminal=true horizon=7 "
                        "offboard=9 goal=(61.900,24.000,12.300)\n")
        status = ("[{at:.3f}] [visual_inertial_odometry_node]: VISUAL_INERTIAL_ODOMETRY "
                  "healthy=false void=true tracked=0 heading_sigma_deg=0.10 "
                  "position_sigma_m=({sx:.2f},{sy:.2f},0.30)\n")
        for log, void_goal, passes in (
                (status.format(at=999.5, sx=0.8, sy=0.6) + acknowledged, True, True),
                (status.format(at=999.5, sx=0.4, sy=0.3) + acknowledged, True, False),
                (status.format(at=1000.5, sx=0.8, sy=0.6) + acknowledged, True, False),
                (status.format(at=999.5, sx=0.8, sy=0.6) + acknowledged, False, False)):
            errors: list[str] = []
            with redirect_stdout(io.StringIO()):
                validator.validate_goal_reached_in_truth(truth, log, errors, void_goal)
            self.assertEqual(errors == [], passes, (log, void_goal, errors))

    def test_a_goal_over_the_open_sky_without_the_signal_is_reached_within_the_published_uncertainty(self) -> None:
        # The owner's word of 2026-11-28 (R2): with no satellite signal at all the goal is judged as under the
        # signal's faults. The true position 3.9 m from the goal; a horizontal sigma of 1.0 m published before
        # it (two sigma plus 2 m = 4 m) reaches it, 0.5 m does not, and with the signal it is 2 m as always.
        directory = Path(tempfile.mkdtemp())
        truth = directory / "gz_pose.csv"
        truth.write_text("".join(
            f"{0.02 * index:.3f},{58.0 + 0.025 * index:.3f},24.0,12.3,1,0,0,0,"
            f"{1000.0 + 0.02 * index:.3f}\n" for index in range(200)), encoding="utf-8")
        acknowledged = ("[1000.100] [production_mppi_node]: MISSION_WAYPOINT_ACKNOWLEDGED "
                        "completed_index=0 waypoint_count=3 terminal=false horizon=7 "
                        "offboard=9 goal=(61.900,24.000,12.300)\n")
        status = ("[999.500] [visual_inertial_odometry_node]: VISUAL_INERTIAL_ODOMETRY "
                  "healthy=true void=false tracked=40 heading_sigma_deg=0.10 "
                  "position_sigma_m=({sx:.2f},{sy:.2f},0.30) unaided_path_m=200.0\n")
        for sigma, without_signal, passes in ((0.8, True, True), (0.4, True, False), (0.8, False, False)):
            errors: list[str] = []
            output = io.StringIO()
            with redirect_stdout(output):
                validator.validate_goal_reached_in_truth(
                    truth, status.format(sx=sigma, sy=0.75 * sigma) + acknowledged, errors,
                    without_signal=without_signal)
            self.assertEqual(errors == [], passes, (sigma, without_signal, errors))
            if passes:
                self.assertIn("without the satellite signal", output.getvalue())
        # The estimator's status line carries the drift of the path flown with no absolute position (K95).
        node = (SCRIPTS.parent / "drone_city_nav/src/visual_inertial_odometry_node_class.hpp").read_text(encoding="utf-8")
        self.assertIn("static constexpr double kUnaidedDriftSigmaShare{0.005};", node)
        self.assertIn("std::sqrt(estimate.position_variance_m2.x() + drift_variance_m2)", node)
        self.assertIn("      ++gnss_fused_;\n      unaided_path_m_ = 0.0;\n", node)
        check = (SCRIPTS / "validate_drone_nav_headless.py").read_text(encoding="utf-8")
        self.assertIn('without_signal=overrides.get("LOCALIZATION_PROFILE", "") == "visual_inertial"', check)

    def test_the_true_position_never_enters_dense_smoke(self) -> None:
        # A zone west of the origin (its x negative: the option is joined with
        # '=' by the runtime, the check reads the manifest's string), dense
        # at 1/m; a thin room of 0.1/m is crossed by design (F4).
        directory = Path(tempfile.mkdtemp())
        truth = directory / "gz_pose.csv"
        truth.write_text("".join(
            f"{0.1 * index:.1f},{-12.0 + 0.1 * index:.3f},40.0,8.0,1,0,0,0,{1000.0 + 0.1 * index:.1f}\n"
            for index in range(100)), encoding="utf-8")  # x from -12 to -2.1
        overrides = {"SMOKE_ZONES": "-20,40,8,10,6,6,0.1;-6,40,8,2,4,4,1.0"}
        errors: list[str] = []
        with redirect_stdout(io.StringIO()):
            evidence.validate_no_entry_into_dense_smoke(truth, overrides, errors)
        self.assertEqual(len(errors), 1, errors)
        self.assertIn("zone 1 of 1/m entered at 5.0 s", errors[0])
        self.assertIn("1.00 m deep", errors[0])
        # The same flight with the dense zone beside the path, and with none.
        for zones, note in (("-20,40,8,10,6,6,0.1;-6,44.1,8,2,4,4,1.0", "never entered"),
                            ("-20,40,8,10,6,6,0.1", "no dense smoke")):
            errors = []
            output = io.StringIO()
            with redirect_stdout(output):
                evidence.validate_no_entry_into_dense_smoke(truth, {"SMOKE_ZONES": zones},
                                                            errors)
            self.assertEqual(errors, [])
            self.assertIn(note, output.getvalue())
        errors = []
        with redirect_stdout(io.StringIO()):
            evidence.validate_no_entry_into_dense_smoke(directory / "none.csv", overrides,
                                                        errors)
        self.assertTrue(any("recorded the true pose" in error for error in errors))

    def test_the_standoff_from_a_heat_source_is_judged_in_truth(self) -> None:
        # Roadmap item 32 (K49): the same path along y 40 at x -12 to -2.1; a
        # source 3 m beside it is within the 4 m standoff from x -8.6 (3.4 s),
        # one 5 m beside it never.
        directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
        truth = directory / "gz_pose.csv"
        truth.write_text("".join(
            f"{0.1 * index:.1f},{-12.0 + 0.1 * index:.3f},40.0,8.0,1,0,0,0,{1000.0 + 0.1 * index:.1f}\n"
            for index in range(100)), encoding="utf-8")
        errors: list[str] = []
        with redirect_stdout(io.StringIO()):
            evidence.validate_standoff_from_heat_sources(
                truth, {"HEAT_SOURCES": "-6,43,8,0.3,500"}, errors)
        self.assertEqual(len(errors), 1, errors)
        self.assertIn("heat source 0 (4 m): within it at 3.4 s", errors[0])
        self.assertIn("3.00 m at the nearest", errors[0])
        for sources, note in (("-6,45,8,0.3,500; 30,30,8,0.3,350", "nearest approach 5.00 m"),
                              ("", "no heat source")):
            errors = []
            output = io.StringIO()
            with redirect_stdout(output):
                evidence.validate_standoff_from_heat_sources(
                    truth, {"HEAT_SOURCES": sources}, errors)
            self.assertEqual(errors, [])
            self.assertIn(note, output.getvalue())
        errors = []
        with redirect_stdout(io.StringIO()):
            evidence.validate_standoff_from_heat_sources(
                directory / "none.csv", {"HEAT_SOURCES": "-6,43,8,0.3,500"}, errors)
        self.assertTrue(any("recorded the true pose" in error for error in errors))

    def test_the_gnss_profiles_report_and_gate_nothing(self) -> None:
        for profile in ("gnss", "gnss_shadow"):
            errors: list[str] = []
            output = io.StringIO()
            with redirect_stdout(output):
                validator.validate_localization_profile(self._manifest(profile), "", "",
                                                        errors)
            self.assertEqual(errors, [])
            self.assertIn(f"OK: localization profile is {profile}", output.getvalue())

    def test_the_lidar_inertial_profile_needs_gnss_off_no_heading_source_and_odometry(
            self) -> None:
        log = self._flight_log(540.0, 200.0)
        px4 = ("x * EKF2_GPS_CTRL [1,2] : 0.0000\nx * EKF2_MAG_TYPE [1,2] : 5.0000\n"
               "x * EKF2_EV_CTRL [1,2] : 11.0000\nx * EKF2_HGT_REF [1,2] : 3.0000\n")
        estimator = ("[1.0] [lidar_inertial_odometry_node]: LIDAR_INERTIAL_ODOMETRY "
                     "healthy=true published=true scans=2000 healthy_scans=1990 "
                     "published_scans=1990 unmapped_imu=0\n")
        health = "".join(
            f"[{stamp:.1f}] [lidar_inertial_odometry_node]: LIDAR_INERTIAL_ODOMETRY "
            f"healthy=true published=true matched={matched} residual_m={residual} "
            f"information={information} degenerate_axes=0 imu_samples=1 scans={scans} "
            f"healthy_scans={healthy}\n"
            for stamp, matched, residual, information, scans, healthy in (
                (99.0, 0.10, 0.900, 0.001, 900, 890),
                (110.0, 0.80, 0.050, 0.200, 1000, 990),
                (200.0, 0.70, 0.060, 0.050, 1900, 1890),
                (300.0, 0.90, 0.040, 0.150, 2900, 2890)))
        errors: list[str] = []
        output = io.StringIO()
        with redirect_stdout(output):
            validator.validate_localization_profile(self._manifest("lidar_inertial"),
                                                    log + estimator + health, px4, errors)
        self.assertEqual(errors, [])
        self.assertIn("the estimator's odometry at 9.9 Hz", output.getvalue())
        # A flight slowed to a half is stamped over twice the wall time: the
        # rate is per second of simulation.
        slowed = self._manifest("lidar_inertial")
        slowed.write_text(json.dumps({"effective_overrides": {
            "LOCALIZATION_PROFILE": "lidar_inertial", "REAL_TIME_FACTOR": "0.5"}}),
            encoding="utf-8")
        output = io.StringIO()
        with redirect_stdout(output):
            validator.validate_localization_profile(slowed, log + estimator + health, px4,
                                                    errors)
        self.assertIn("the estimator's odometry at 19.9 Hz", output.getvalue())
        # The report before readiness is left out of the flight.
        self.assertIn("OK: lidar-inertial estimator health: matched share p50 0.80 min "
                      "0.70, residual p50 0.050 m max 0.060 m, weakest-axis information "
                      "p50 0.150 min 0.050, 0 of 1900 scans without a valid estimate",
                      output.getvalue())

        errors = []
        with redirect_stdout(io.StringIO()):
            validator.validate_localization_profile(
                self._manifest("lidar_inertial"),
                log + estimator + health.replace("healthy_scans=2890", "healthy_scans=2887"),
                px4, errors)
        self.assertEqual(len(errors), 1)
        self.assertIn("stays valid through the flight", errors[0])
        self.assertIn("3 of 1900 scans without a valid estimate", errors[0])

        errors = []
        with redirect_stdout(io.StringIO()):
            validator.validate_localization_profile(
                self._manifest("lidar_inertial"),
                log + estimator + health + "[2.0] [simulation_heading_source_node]: ready\n",
                px4.replace("EKF2_GPS_CTRL [1,2] : 0.0000", "EKF2_GPS_CTRL [1,2] : 7.0000"),
                errors)
        self.assertEqual(len(errors), 2)
        self.assertIn("sets EKF2_GPS_CTRL to 0 (7)", errors[0])
        self.assertIn("without the simulation heading source", errors[1])

        errors = []
        with redirect_stdout(io.StringIO()):
            validator.validate_localization_profile(
                self._manifest("lidar_inertial"),
                log + health + estimator.replace("published_scans=1990", "published_scans=400"),
                px4,
                errors)
        self.assertEqual(len(errors), 1)
        self.assertIn("5 Hz or more (2.0 Hz)", errors[0])

        # Under the step controller the log's wall clock is not the flight's time: the rate is not judged
        # (r5068: 10 Hz of simulation read as 2.5 Hz).
        stepped = self._manifest("lidar_inertial")
        stepped.write_text(json.dumps({"effective_overrides": {
            "LOCALIZATION_PROFILE": "lidar_inertial", "STEP_CONTROLLER": "on"}}), encoding="utf-8")
        errors = []
        output = io.StringIO()
        with redirect_stdout(output):
            validator.validate_localization_profile(
                stepped, log + health + estimator.replace("published_scans=1990", "published_scans=400"),
                px4, errors)
        self.assertEqual(errors, [])
        self.assertIn("not measured in a flight under the step controller", output.getvalue())

    def test_every_flight_records_its_resources_before_the_capture_gate(self) -> None:
        # The resource record starts before the early return that keeps the
        # dynamics records to single-vehicle 3D flights, so a static-map or a
        # cooperative flight records its resources too.
        evidence_runtime = EVIDENCE_RUNTIME.read_text(encoding="utf-8")
        container = CONTAINER_RUNNER.read_text(encoding="utf-8")

        start = evidence_runtime.index("start_runtime_evidence_capture() {")
        capture = evidence_runtime.index("capture_process_resources.py", start)
        gate = evidence_runtime.index('if bool_is_true "${multi_vehicle_mission}"', start)
        self.assertLess(capture, gate)
        self.assertIn('"${runtime_artifact_dir}/resources.csv"', evidence_runtime)
        self.assertIn('"${runtime_artifact_dir}/resources_host.json"', evidence_runtime)
        self.assertIn('DRONE_GAZEBO_DEV_IMAGE="${image_name}"', container)


class InjectedGoalTruthFloodTest(unittest.TestCase):
    """The truth flood of an injected unreachable goal, bounded by the space
    the planner flies in (roadmap item 17 stage 8)."""

    @staticmethod
    def walled_room():
        import numpy as np  # noqa: PLC0415

        bounds = SimpleNamespace(origin_x_m=0.0, origin_y_m=0.0, origin_z_m=0.0,
                                 resolution_m=1.0)
        occupied = np.zeros((20, 20, 20), dtype=bool)
        # Walls from the floor to 10 m around a room from 4 to 14 m.
        occupied[4, 4:15, :11] = occupied[14, 4:15, :11] = True
        occupied[4:15, 4, :11] = occupied[4:15, 14, :11] = True
        return occupied, bounds

    def test_walls_under_the_band_s_ceiling_close_the_room(self) -> None:
        occupied, bounds = self.walled_room()
        finding = evidence.truth_flood_finding(
            occupied, bounds, (9.5, 9.5, 5.5), (40.0, 9.5, 5.0),
            ((-100.0, 100.0), (-100.0, 100.0), (1.0, 9.0)))
        self.assertTrue(finding.startswith("OK"), finding)

    def test_a_band_above_the_walls_leaves_the_grid_where_the_space_goes_on(
            self) -> None:
        occupied, bounds = self.walled_room()
        finding = evidence.truth_flood_finding(
            occupied, bounds, (9.5, 9.5, 5.5), (40.0, 9.5, 5.0),
            ((-100.0, 100.0), (-100.0, 100.0), (1.0, 15.0)))
        self.assertTrue(finding.startswith("FAIL"), finding)
        self.assertIn("x+", finding)

    def test_the_planner_s_grid_edge_is_a_wall(self) -> None:
        occupied, bounds = self.walled_room()
        finding = evidence.truth_flood_finding(
            occupied, bounds, (9.5, 9.5, 5.5), (40.0, 9.5, 5.0),
            ((5.0, 13.0), (5.0, 13.0), (1.0, 15.0)))
        self.assertTrue(finding.startswith("OK"), finding)

    def test_a_goal_the_flood_reaches_fails(self) -> None:
        occupied, bounds = self.walled_room()
        finding = evidence.truth_flood_finding(
            occupied, bounds, (9.5, 9.5, 5.5), (12.5, 12.5, 30.0),
            ((-100.0, 100.0), (-100.0, 100.0), (1.0, 9.0)))
        self.assertIn("reaches the goal", finding)


if __name__ == "__main__":
    unittest.main()
