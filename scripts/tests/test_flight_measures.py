#!/usr/bin/env python3
"""tools/flight_measures.py reads one flight's record into one table row: a free flight is judged by the host's
verdict (specification A7), a stepped one by the step controller's own record (roadmap item 36)."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOL = Path(__file__).resolve().parents[2] / "tools" / "flight_measures.py"


CHECKED = ("OK: mean flight speed is 2.100 m/s: 420.0 m in 200.0 s of simulation time\n"
           "FAIL: the goal was not reached\n")


def measured(overrides: dict[str, str], factor: float, step_rows: list[str] | None = None,
             check: str = CHECKED) -> list[str]:
    """The cells of the row the tool prints for a flight of four seconds with these overrides."""
    with tempfile.TemporaryDirectory() as directory:
        run = Path(directory) / "log" / "runs" / "r1"
        (run / "mppi").mkdir(parents=True)
        (Path(directory) / "log" / "tools").mkdir()
        (run / "manifest.json").write_text(json.dumps({"effective_overrides": overrides}))
        rows = ["stamp_s,pid,name,gpu_utilization_percent,gpu_memory_used_bytes,real_time_factor"]
        for second in range(4):
            # Two processes a second: a stamp is counted once.
            rows += [f"{100 + second}.0,1,make,nan,0,{factor}",
                     f"{100 + second}.0,2,gz,{20 + 10 * second},{2**30},{factor}"]
        (run / "resources.csv").write_text("\n".join(rows) + "\n")
        (run / "ros_drone_nav.log").write_text("".join(
            f"LIDAR_INERTIAL_ODOMETRY healthy=true pose_age_max_ms={age} scan_ms=20.0\n" for age in (40, 50, 60) * 3))
        (run / "mppi" / "mppi_ticks.jsonl").write_text("".join(
            json.dumps({"tick_total_ms": tick, "controller_ms": 10.0}) + "\n" for tick in (20.0, 30.0, 40.0)))
        if step_rows is not None:
            (run / "step_controller.csv").write_text("\n".join(
                ["sim_s,steps,sensor_timeouts,runaways,timeouts,wall_speed"] + step_rows) + "\n")
        (Path(directory) / "log" / "tools" / "run_r1.log").write_text(check)
        output = subprocess.run([sys.executable, str(TOOL), "r1"], cwd=directory, capture_output=True, text=True,
                                check=True).stdout
    return [cell.strip() for cell in output.splitlines()[2].split("|")[1:-1]]


class FlightMeasuresTest(unittest.TestCase):
    def test_a_free_flight_is_judged_by_the_hosts_verdict(self) -> None:
        cells = measured({"NAVIGATION_SENSOR_PROFILE": "lidar", "FLIGHT_CPUSET": "0-5",
                          "FLIGHT_NAMESPACES": "private"}, 1.0)
        self.assertEqual(cells[:9], ["r1", "lidar", "free", "0-5", "private", "yes", "1.00", "1.00", "1.0"])
        self.assertEqual(cells[9], "60 / 60")
        self.assertEqual(cells[10:14], ["30.0 / 39.0", "10.0 / 10.0", "none", "20.0 / 20.0"])
        self.assertEqual(cells[14:], ["2.100", "1 FAIL: the goal was not reached", "1024", "35"])

    def test_a_free_flight_the_host_slowed_does_not_count(self) -> None:
        cells = measured({"NAVIGATION_SENSOR_PROFILE": "lidar"}, 0.6)
        self.assertEqual(cells[3:5], ["all", "host"])
        self.assertTrue(cells[5].startswith("no: real-time factor 0.60 at p50 under 0.97"), cells[5])
        # A flight stopped before its mission check has a log and no verdict in it.
        self.assertEqual(measured({"NAVIGATION_SENSOR_PROFILE": "lidar"}, 0.6, check="stopped\n")[15], "no check")

    def test_a_stepped_flight_is_judged_by_the_controllers_record(self) -> None:
        overrides = {"NAVIGATION_SENSOR_PROFILE": "lidar", "STEP_CONTROLLER": "on"}
        cells = measured(overrides, 0.3, ["1.0,50,0,0,0,0.50", "2.0,100,3,0,0,0.25"])
        self.assertEqual(cells[2], "stepped")
        self.assertEqual(cells[5], "yes: 100 steps, 0 runaways, 0 timeouts, 3 sensor timeouts")
        # Two windows of one simulation second each, 2 and 4 wall seconds: 2 s in 6 s.
        self.assertEqual(cells[7], "0.33")
        self.assertEqual(measured(overrides, 0.3, ["1.0,50,0,0,2,0.50"])[5],
                         "no: 50 steps, 0 runaways, 2 timeouts, 0 sensor timeouts")
        self.assertEqual(measured(overrides, 0.3)[5], "no: the step controller left no record")


if __name__ == "__main__":
    unittest.main()
