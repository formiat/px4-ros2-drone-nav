"""The lidar set's loop closure (roadmap item 41, specification K107): the estimator node declares its mode, the
configuration carries it, and the replay of a record runs it."""

import pathlib
import unittest

REPOSITORY = pathlib.Path(__file__).resolve().parents[2]


class LidarLoopClosureContract(unittest.TestCase):
    def test_the_node_declares_the_mode_the_configuration_carries(self):
        node = (REPOSITORY / "drone_city_nav/src/lidar_inertial_odometry_node.cpp").read_text()
        self.assertIn('declare_parameter<std::string>("loop_closure", "off")', node)
        configuration = (REPOSITORY / "drone_city_nav/config/urban_mvp.yaml").read_text()
        block = configuration[configuration.index("lidar_inertial_odometry_node:"):]
        block = block[:block.index("\n\n") if "\n\n" in block else len(block)]
        self.assertRegex(block, r'\n    loop_closure: "(act|measure|off)"\n')

    def test_the_node_and_the_replay_take_a_reading_at_the_same_scan(self):
        node = (REPOSITORY / "drone_city_nav/src/lidar_inertial_odometry_node.cpp").read_text()
        replay = (REPOSITORY / "tools/lio/replay_lio.cpp").read_text()
        self.assertIn("++loop_reading_scans_ >= kLidarLoopReadingScans", node)
        self.assertIn("scan_count + static_cast<std::size_t>(kLidarLoopReadingScans)", replay)

    def test_the_replay_of_a_record_runs_the_closure(self):
        replay = (REPOSITORY / "tools/lio/replay_lio.cpp").read_text()
        self.assertIn('k == "closure"', replay)
        self.assertIn("closure.read(added.index", replay)
        self.assertIn("lidar_loop_closure", (REPOSITORY / "tools/lio/build_replay.sh").read_text())


if __name__ == "__main__":
    unittest.main()
