#!/usr/bin/env python3
"""Specification K129: the forward stereo pair as the source of an axis the lidar's scans do not observe. On the
lidar set with the camera block mounted the visual-inertial estimator runs beside the lidar-inertial one, gives
the autopilot nothing and publishes the body's velocity; the lidar-inertial estimator reads it; on every other
set neither changes."""

from __future__ import annotations

import os
import re
import signal
import subprocess
import sys
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
NODE = REPOSITORY / "install/drone_city_nav/lib/drone_city_nav/lidar_inertial_odometry_node"
DOUBLE = Path(__file__).with_name("axis_source_double.py")
sys.path.insert(0, str(REPOSITORY / "drone_city_nav/launch"))

import localization_profile  # noqa: E402


class AxisSourceTest(unittest.TestCase):
    def test_the_pair_is_the_source_on_the_lidar_set_with_the_block_alone(self) -> None:
        overrides = localization_profile.axis_source_overrides("lidar", "stereo_tof", "lidar_inertial")
        self.assertIsNotNone(overrides)
        visual, lidar = overrides
        self.assertIs(visual["publish_to_autopilot"], False)
        self.assertEqual(visual["body_velocity_topic"], lidar["outside_velocity_topic"])
        # And the magnetometer the block's node relays, the lidar estimator's outside heading (specification K133).
        self.assertEqual("/magnetometer/magnetic_field", lidar["magnetic_field_topic"])
        for sensors, cameras, localization in (
                ("lidar", "none", "lidar_inertial"),  # the lidar set as it flies everywhere else
                ("stereo_tof", "stereo_tof", "visual_inertial"),  # the camera set
                ("lidar", "stereo_tof", "hybrid"),  # the open sky's full set: the pair's estimate is the vehicle's
                ("lidar", "stereo_tof", "gnss_shadow")):
            self.assertIsNone(localization_profile.axis_source_overrides(sensors, cameras, localization))

    def test_the_launch_gives_both_estimators_their_parameters(self) -> None:
        launch = (REPOSITORY / "drone_city_nav/launch/city_nav.launch.py").read_text(encoding="utf-8")
        self.assertIn("axis_source = axis_source_overrides(navigation_sensors, cameras, localization)", launch)
        self.assertIn("visual_inertial_overrides = dict(axis_source[0])", launch)
        self.assertIn("lidar_inertial_overrides.update(axis_source[1])", launch)

    def test_the_nodes_carry_the_velocity_and_the_lidars_reads_it_only_when_named(self) -> None:
        visual = (REPOSITORY / "drone_city_nav/src/visual_inertial_odometry_node.cpp").read_text(encoding="utf-8")
        self.assertIn('"body_velocity_topic",', visual)
        self.assertIn('"/drone_city_nav/visual_inertial_odometry/body_velocity"),', visual)
        lidar = (REPOSITORY / "drone_city_nav/src/lidar_inertial_odometry_node.cpp").read_text(encoding="utf-8")
        self.assertIn('declare_parameter<std::string>("outside_velocity_topic", "")', lidar)
        self.assertIn("if (!outside_velocity_topic.empty()) {", lidar)
        self.assertIn("odometry_->observeBodyVelocity(", lidar)
        self.assertEqual(localization_profile.BODY_VELOCITY_TOPIC,
                         "/drone_city_nav/visual_inertial_odometry/body_velocity")

    def test_the_series_tool_flies_the_tunnels_with_the_block_mounted(self) -> None:
        series = (REPOSITORY / "tools/world_series.sh").read_text(encoding="utf-8")
        self.assertIn(
            "axis) pairs=(REAL_TIME_FACTOR=0.35 NAVIGATION_SENSOR_PROFILE=lidar CAMERA_PROFILE=stereo_tof) ;;",
            series)
        # The set belongs to the worlds with tunnels: refused elsewhere before any flight.
        for spec in ("urban-axis:1", "open-sky-axis:1"):
            refused = subprocess.run([str(REPOSITORY / "tools/world_series.sh"), "1", spec],
                                     capture_output=True, text=True, check=False)
            self.assertEqual(refused.returncode, 2)
            self.assertIn(spec, refused.stderr)


def estimator(domain: int, topic: str) -> tuple[subprocess.Popen, subprocess.Popen]:
    """The lidar-inertial node alone with the double of the stack round it, in a ROS domain of their own."""
    environment = {**os.environ, "ROS_DOMAIN_ID": str(domain)}
    setup = f"source '{REPOSITORY}/install/setup.bash' && exec "
    named = f" -p outside_velocity_topic:={topic}" if topic else ""
    node = subprocess.Popen(
        # The double's IMU runs at 100 Hz: half a second of rest is fifty samples of it.
        ["bash", "-c", f"{setup}'{NODE}' --ros-args -p px4_clock_is_ros_clock:=true "
                       f"-p minimum_rest_samples:=50{named}"],
        env=environment, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN))
    double = subprocess.Popen(["bash", "-c", f"{setup}python3 '{DOUBLE}' 14"], env=environment,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return node, double


class AxisSourceProcessTest(unittest.TestCase):
    """The node's own branch, which no kept bag executes: the outside velocity read from its topic, queued by its
    stamp and taken along the corridor's axis; and not read where the launch names no topic."""

    @classmethod
    def setUpClass(cls) -> None:
        runs = {"named": estimator(97, "/axis_source_test/body_velocity"), "unnamed": estimator(98, "")}
        cls.logs = {}
        for name, (node, double) in runs.items():
            try:
                double.communicate(timeout=60.0)
            finally:
                node.terminate()
                try:
                    log, _ = node.communicate(timeout=10.0)
                except subprocess.TimeoutExpired:
                    node.kill()
                    log, _ = node.communicate()
            cls.logs[name] = log

    @staticmethod
    def lines(log: str) -> list[tuple[bool, int, int]]:
        return [(healthy == "true", int(degenerate), int(taken)) for healthy, degenerate, taken in re.findall(
            r"LIDAR_INERTIAL_ODOMETRY healthy=(\w+) .*? degenerate_axes=(\d+) .*? outside_velocity_scans=(\d+)", log)]

    def test_the_node_takes_the_velocity_along_the_axis_its_scans_do_not_observe(self) -> None:
        lines = self.lines(self.logs["named"])
        self.assertTrue(lines, self.logs["named"][-3000:])
        self.assertTrue(all(healthy for healthy, _, _ in lines[1:]), self.logs["named"][-3000:])
        self.assertEqual(lines[-1][1], 1)
        # Every scan of the corridor leaves its axis open; ten seconds of them took the reading.
        self.assertGreaterEqual(lines[-1][2], 60)

    def test_without_a_topic_named_the_node_reads_none(self) -> None:
        lines = self.lines(self.logs["unnamed"])
        self.assertTrue(lines, self.logs["unnamed"][-3000:])
        self.assertEqual(lines[-1][1], 1)
        self.assertEqual({taken for _, _, taken in lines}, {0})


if __name__ == "__main__":
    unittest.main()
