#!/usr/bin/env python3
"""Specification K131: the flight supervisor's safety area comes from the
scenario's environment (SAFETY_AREA_BOUNDS_M), through the container's
whitelist, the run script and the launch to the six parameters the supervisor
declares, and is recorded in the manifest; without it the supervisor is given
none."""

from __future__ import annotations

import re
import sys
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPOSITORY / "drone_city_nav" / "launch"))

from launch_overrides import safety_area_parameters  # noqa: E402


class SafetyAreaContractTest(unittest.TestCase):
    def test_the_box_becomes_the_supervisors_six_parameters(self) -> None:
        self.assertEqual({}, safety_area_parameters(""))
        self.assertEqual({}, safety_area_parameters("  "))
        parameters = safety_area_parameters("-35,-35,0,85,50,20")
        self.assertEqual(
            {
                "safety_area_minimum_x_m": -35.0,
                "safety_area_minimum_y_m": -35.0,
                "safety_area_minimum_z_m": 0.0,
                "safety_area_maximum_x_m": 85.0,
                "safety_area_maximum_y_m": 50.0,
                "safety_area_maximum_z_m": 20.0,
            },
            parameters,
        )
        # The names are the ones the supervisor declares.
        supervisor = (REPOSITORY / "flight_supervisor/src/main.rs").read_text()
        self.assertEqual(
            sorted(parameters), sorted(re.findall(r'number\("(safety_area_\w+)", f64::NAN\)', supervisor))
        )
        for wrong in ("1,2,3", "0,0,0,1,0,1", "0,0,0,1,1"):
            with self.assertRaises(RuntimeError):
                safety_area_parameters(wrong)
        with self.assertRaises(ValueError):
            safety_area_parameters("a,b,c,d,e,f")

    def test_the_variable_reaches_the_supervisor_and_the_manifest(self) -> None:
        self.assertIn("  SAFETY_AREA_BOUNDS_M\n", (REPOSITORY / "scripts/container_run.sh").read_text())
        runner = (REPOSITORY / "scripts/run_drone_nav_sim.sh").read_text()
        self.assertIn('normalize_route_volume_bounds "${SAFETY_AREA_BOUNDS_M}"', runner)
        self.assertIn('safety_area_bounds_m:="${safety_area_bounds_m}"', runner)
        self.assertIn("    SAFETY_AREA_BOUNDS_M \\\n",
                      (REPOSITORY / "scripts/runtime_evidence_runtime.sh").read_text())
        self.assertIn('"safety_area_bounds_m"',
                      (REPOSITORY / "drone_city_nav/launch/launch_arguments.py").read_text())
        launch = (REPOSITORY / "drone_city_nav/launch/city_nav.launch.py").read_text()
        self.assertIn('LaunchConfiguration("safety_area_bounds_m")', launch)
        supervisor_node = launch[launch.index('executable="flight_supervisor"'):]
        self.assertIn("safety_area_parameters(", supervisor_node[:1200])


if __name__ == "__main__":
    unittest.main()
