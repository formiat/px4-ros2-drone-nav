"""The IMU stream's failures stay an evaluation component: no production source reads
them, and the runtime points the camera estimator at the relay only when they are on.
The relay is the Rust package's (drone_fault_relays), where its schedules are tested."""
import re
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
RELAY_SUFFIX = re.search(r'pub const RELAY_SUFFIX: &str = "([^"]+)";',
                         (REPOSITORY / "drone_fault_relays/src/imu.rs").read_text()).group(1)


class ImuStreamFaultContractTest(unittest.TestCase):
    def test_no_production_source_reads_the_injection(self) -> None:
        production = REPOSITORY / "drone_city_nav"
        for path in production.rglob("*"):
            if path.suffix not in {".cpp", ".hpp", ".yaml", ".msg"}:
                continue
            text = path.read_text(errors="ignore")
            for word in ("imu_stream_fault", "IMU_FAULT"):
                self.assertNotIn(word, text, f"{path} reads the injection")

    def test_the_runtime_points_the_estimator_at_the_relay(self) -> None:
        runtime = (REPOSITORY / "scripts" / "run_drone_nav_sim.sh").read_text()
        self.assertIn(f"imu_topic_suffix:={RELAY_SUFFIX}", runtime)
        # The flight builds the relays it starts.
        self.assertIn("--packages-select px4_ros2_cpp drone_city_nav drone_fault_relays", runtime)
        launch = (REPOSITORY / "drone_city_nav" / "launch" / "city_nav.launch.py").read_text()
        self.assertIn('"px4_sensor_combined_topic"', launch)
        evidence = (REPOSITORY / "scripts" / "runtime_evidence_runtime.sh").read_text()
        self.assertIn('"${colcon_install_base}/drone_fault_relays/lib/drone_fault_relays/imu_stream_faults"', evidence)


if __name__ == "__main__":
    unittest.main()
