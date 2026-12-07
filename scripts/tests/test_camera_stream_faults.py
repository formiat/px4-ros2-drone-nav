#!/usr/bin/env python3
"""Roadmap item 17 stage 5: the camera stream's failures stay an evaluation
component. The camera driver reads the pair from the relay's topics and is
never told when or how the stream fails. The relay is the Rust package's
(drone_fault_relays), where its schedules are tested."""

from __future__ import annotations

import re
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
RELAY_SUFFIX = re.search(r'pub const RELAY_SUFFIX: &str = "([^"]+)";',
                         (REPOSITORY / "drone_fault_relays/src/camera.rs").read_text()).group(1)


class CameraStreamFaultContractTest(unittest.TestCase):
    def test_no_production_source_reads_the_injection(self) -> None:
        production = REPOSITORY / "drone_city_nav"
        for path in production.rglob("*"):
            if path.suffix not in {".cpp", ".hpp", ".py", ".yaml", ".msg"}:
                continue
            text = path.read_text(errors="ignore")
            for word in ("stream_fault", "STREAM_FAULT", "camera_stream"):
                self.assertNotIn(word, text, f"{path} reads the injection")

    def test_the_runtime_points_the_driver_at_the_relay(self) -> None:
        # The suffix is appended by the helper the runtime sources (its size limit).
        runtime = (REPOSITORY / "scripts" / "simulation_resource_runtime.sh").read_text()
        self.assertIn(
            f"stereo_image_topic_suffix:={RELAY_SUFFIX}", runtime)
        self.assertIn("append_sensor_relay_launch_args",
                      (REPOSITORY / "scripts" / "run_drone_nav_sim.sh").read_text())
        evidence = (REPOSITORY / "scripts" / "runtime_evidence_runtime.sh").read_text()
        self.assertIn('"${colcon_install_base}/drone_fault_relays/lib/drone_fault_relays/camera_stream_faults"',
                      evidence)


if __name__ == "__main__":
    unittest.main()
