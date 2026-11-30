#!/usr/bin/env python3
"""The self filter's cylinder held to what it is for (specification K97): the configuration's three numbers and the
defaults written in the filter's header agree, and the cylinder holds the planner's model of the body (its envelope)
and the airframe it was measured on."""

from __future__ import annotations

import re
import unittest
from pathlib import Path

import yaml

REPOSITORY = Path(__file__).resolve().parents[2]
HEADER = REPOSITORY / "drone_city_nav/include/drone_city_nav/lidar_self_filter.hpp"
CONFIGURATION = REPOSITORY / "drone_city_nav/config/urban_mvp.yaml"
EXTRINSICS = REPOSITORY / "drone_city_nav/config/sensor_extrinsics.yaml"
NAMES = {"horizontal_radius_m": "lidar_self_filter_radius_m", "upward_extent_m": "lidar_self_filter_upward_extent_m",
         "downward_extent_m": "lidar_self_filter_downward_extent_m"}
# The farthest return the lidar had off the x500 (tools/self_returns.py, r2918): a rotor's tip.
OWN_REACH_M = 0.394


class SelfFilterConfigTest(unittest.TestCase):
    def setUp(self) -> None:
        configuration = yaml.safe_load(CONFIGURATION.read_text())
        self.memory = configuration["obstacle_memory_3d_node"]["ros__parameters"]
        self.planner = configuration["production_mppi_node"]["ros__parameters"]
        self.extrinsics = yaml.safe_load(EXTRINSICS.read_text())

    def test_the_configuration_and_the_header_state_one_cylinder(self) -> None:
        header = HEADER.read_text()
        for field, parameter in NAMES.items():
            default = re.search(rf"double {field}\{{([0-9.]+)\}};", header)
            self.assertIsNotNone(default, field)
            self.assertAlmostEqual(float(default.group(1)), self.memory[parameter], places=6, msg=field)

    def test_the_cylinder_holds_the_planners_model_of_the_body(self) -> None:
        self.assertGreater(self.memory["lidar_self_filter_radius_m"], self.planner["physical_footprint_radius_m"])
        self.assertGreater(self.memory["lidar_self_filter_downward_extent_m"],
                           self.planner["physical_footprint_lower_extent_m"])
        self.assertGreater(self.memory["lidar_self_filter_upward_extent_m"],
                           self.planner["physical_footprint_upper_extent_m"])

    def test_the_cylinder_holds_the_airframe(self) -> None:
        self.assertGreater(self.memory["lidar_self_filter_radius_m"], OWN_REACH_M)
        self.assertGreater(self.memory["lidar_self_filter_downward_extent_m"], self.extrinsics["base_link_height_m"])


if __name__ == "__main__":
    unittest.main()
