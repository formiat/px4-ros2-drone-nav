#!/usr/bin/env python3
"""Roadmap item 27 block 2: the onboard build. Everything that needs Gazebo or
SDFormat stands behind DRONE_CITY_NAV_ENABLE_SIMULATION, the Dockerfile has an
onboard stage without Gazebo (CUDA 13 on amd64, none on arm64), the
development image is its dev stage, and the Orin's CUDA architecture is
among the MPPI's."""

from __future__ import annotations

import re
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]


class OnboardBuildContractTest(unittest.TestCase):
    def test_gazebo_stands_behind_the_option(self) -> None:
        cmake = (REPOSITORY / "drone_city_nav/CMakeLists.txt").read_text()
        self.assertIn("option(DRONE_CITY_NAV_ENABLE_SIMULATION", cmake)
        # Every line naming a Gazebo, SDFormat or ros_gz target or package sits
        # inside an if(DRONE_CITY_NAV_ENABLE_SIMULATION) block.
        depth: list[bool] = []
        for number, line in enumerate(cmake.splitlines(), 1):
            text = line.strip()
            if text.startswith("if("):
                depth.append("DRONE_CITY_NAV_ENABLE_SIMULATION" in text)
            elif text.startswith("endif("):
                depth.pop()
            elif re.search(r"gz-[a-z]+[0-9]+|sdformat14|ros_gz_interfaces", text) and not text.startswith("#"):
                self.assertTrue(any(depth), f"line {number} outside the option: {text}")
        self.assertIn('"75;86;87"', cmake)

    def test_the_onboard_stage_carries_no_gazebo(self) -> None:
        dockerfile = (REPOSITORY / "docker/Dockerfile").read_text()
        self.assertIn("FROM px4io/px4-dev:v1.17.0 AS dev", dockerfile)
        onboard = dockerfile[dockerfile.index("FROM ros:jazzy-ros-base AS onboard"):]
        self.assertNotIn("gz-", onboard)
        self.assertIn("cuda-compiler-13-0", onboard)
        self.assertIn("ARG CUDA=on", onboard)
        self.assertIn("--target dev", (REPOSITORY / "scripts/build_dev_image.sh").read_text())
        script = (REPOSITORY / "tools/onboard_image.sh").read_text()
        self.assertIn("-DDRONE_CITY_NAV_ENABLE_SIMULATION=OFF", script)
        # The package's options reach the package alone: px4_ros2_cpp is built before it without them.
        self.assertIn("build --packages-select px4_ros2_cpp \\\n", script)
        self.assertIn("build --packages-select drone_city_nav \\\n", script)
        self.assertIn("--arm64) arch=arm64; platform=linux/arm64; cuda=off", script)
        # The flight supervisor (roadmap item 44) is carried on board whatever the simulation's option says: a
        # package of its own, built and tested in the Rust layer over the onboard stage.
        self.assertIn('--build-arg "BASE=${image}"', script)
        self.assertIn("--file docker/Dockerfile.rust", script)
        self.assertIn("build --packages-select flight_supervisor \\\n", script)
        self.assertIn("cargo test --manifest-path /workspace/flight_supervisor/Cargo.toml", script)
        self.assertNotIn("SIMULATION", (REPOSITORY / "flight_supervisor/Cargo.toml").read_text())
        manifest = (REPOSITORY / "flight_supervisor/package.xml").read_text()
        self.assertEqual(re.findall(r"<depend>([^<]+)</depend>", manifest),
                         ["builtin_interfaces", "drone_city_nav", "px4_msgs", "std_msgs"])


if __name__ == "__main__":
    unittest.main()
