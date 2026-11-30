#!/usr/bin/env python3
"""The self filter's two cylinders held to the airframe they were measured on (specification K97): the
configuration's numbers and the defaults written in the filter's header agree, the first cylinder holds the x500's
rotors and feet and ends short of the camera set's nearest return, and the second holds the planner's model of the
body."""

from __future__ import annotations

import re
import unittest
from pathlib import Path

import yaml

REPOSITORY = Path(__file__).resolve().parents[2]
HEADER = REPOSITORY / "drone_city_nav/include/drone_city_nav/lidar_self_filter.hpp"
CONFIGURATION = REPOSITORY / "drone_city_nav/config/urban_mvp.yaml"
EXTRINSICS = REPOSITORY / "drone_city_nav/config/sensor_extrinsics.yaml"
VISION = REPOSITORY / "drone_city_nav/launch/sensor_profile.py"
NAMES = {"horizontal_radius_m": "lidar_self_filter_radius_m", "upward_extent_m": "lidar_self_filter_upward_extent_m",
         "downward_extent_m": "lidar_self_filter_downward_extent_m",
         "memory_horizontal_radius_m": "lidar_self_filter_memory_radius_m",
         "memory_upward_extent_m": "lidar_self_filter_memory_upward_extent_m",
         "memory_downward_extent_m": "lidar_self_filter_memory_downward_extent_m"}
# The x500's rotor tips, from the body's axis (docs/design_questions.md), and its feet under base_link.
ROTOR_REACH_M = 0.386


class SelfFilterConfigTest(unittest.TestCase):
    def setUp(self) -> None:
        self.parameters = yaml.safe_load(CONFIGURATION.read_text())["obstacle_memory_3d_node"]["ros__parameters"]
        self.extrinsics = yaml.safe_load(EXTRINSICS.read_text())

    def test_the_configuration_and_the_header_state_one_cylinder(self) -> None:
        header = HEADER.read_text()
        for field, parameter in NAMES.items():
            default = re.search(rf"double {field}\{{([0-9.]+)\}};", header)
            self.assertIsNotNone(default, field)
            self.assertAlmostEqual(float(default.group(1)), self.parameters[parameter], places=6, msg=field)

    def test_the_cylinder_holds_the_airframe(self) -> None:
        self.assertGreater(self.parameters["lidar_self_filter_radius_m"], ROTOR_REACH_M)
        self.assertGreater(self.parameters["lidar_self_filter_downward_extent_m"],
                           self.extrinsics["base_link_height_m"])

    def test_the_memory_cylinder_holds_the_planners_body(self) -> None:
        planner = yaml.safe_load(CONFIGURATION.read_text())["production_mppi_node"]["ros__parameters"]
        self.assertGreater(self.parameters["lidar_self_filter_memory_radius_m"],
                           planner["physical_footprint_radius_m"])
        self.assertGreater(self.parameters["lidar_self_filter_memory_downward_extent_m"],
                           planner["physical_footprint_lower_extent_m"])
        self.assertGreater(self.parameters["lidar_self_filter_memory_upward_extent_m"],
                           planner["physical_footprint_upper_extent_m"])

    def test_the_cylinder_ends_short_of_the_camera_sets_nearest_return(self) -> None:
        minimum_range = float(re.search(r'"lidar_3d_minimum_range_m": ([0-9.]+)', VISION.read_text()).group(1))
        radius = self.parameters["lidar_self_filter_radius_m"]
        for side in ("front", "back", "left", "right"):
            x, y, _ = self.extrinsics[f"tof_{side}"]["position_m"]
            self.assertLess(radius, (x * x + y * y) ** 0.5 + minimum_range, side)
        down = -self.extrinsics["tof_down"]["position_m"][2] + minimum_range
        up = self.extrinsics["tof_up"]["position_m"][2] + minimum_range
        self.assertLess(self.parameters["lidar_self_filter_downward_extent_m"], down)
        self.assertLess(self.parameters["lidar_self_filter_upward_extent_m"], up)


if __name__ == "__main__":
    unittest.main()
