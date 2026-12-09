#!/usr/bin/env python3
"""The stack bag and its replay (roadmap item 27 block 6): the topics the recorder takes cover what the stack reads
and what it writes, the flight writes its launch arguments and stops the recorder before its processes, the launch
runs the stack without Gazebo on request, and the comparison's measures read as they should."""

from __future__ import annotations

import importlib.util
import math
import sys
import tempfile
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPOSITORY / "scripts"))

import stack_bag_topics as topics  # noqa: E402


def load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


compare = load_module("replay_compare", REPOSITORY / "tools" / "replay_compare.py")
imu_losses = load_module("bag_imu_losses", REPOSITORY / "tools" / "bag_imu_losses.py")


class StackBagTopicsTest(unittest.TestCase):
    def test_the_inputs_follow_the_profiles_and_never_meet_the_outputs(self) -> None:
        cameras = topics.inputs("stereo_tof", "stereo_tof")
        lidar = topics.inputs("lidar", "none")
        for topic in ("/stereo/left/image", "/tof/down/points", "/magnetometer/magnetic_field"):
            self.assertIn(topic, cameras)
            self.assertNotIn(topic, lidar)
        self.assertIn("/lidar_3d/points", lidar)
        self.assertNotIn("/lidar_3d/points", cameras)
        for inputs in (cameras, lidar):
            self.assertIn("/fmu/out/sensor_combined", inputs)
            self.assertIn("/drone_city_nav/operator_command", inputs)
            self.assertNotIn(topics.CLOCK, inputs)
            self.assertEqual([], [t for t in inputs if t in topics.OUTPUTS])

    def test_the_autopilot_topics_the_configuration_names_are_inputs(self) -> None:
        import re
        configuration = (REPOSITORY / "drone_city_nav/config/urban_mvp.yaml").read_text(encoding="utf-8")
        named = set(re.findall(r"(/fmu/out/[a-z_0-9]+)", configuration))
        self.assertTrue(named)
        self.assertEqual(set(), named - set(topics.INPUTS_COMMON), "an autopilot topic the stack reads is not recorded")

    def test_a_bag_filters_the_topics_it_holds(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            (Path(temp) / "metadata.yaml").write_text(
                "rosbag2_bagfile_information:\n  topics_with_message_count:\n"
                "    - topic_metadata:\n        name: /stereo/left/image\n        type: sensor_msgs/msg/Image\n"
                "    - topic_metadata:\n        name: /clock\n        type: rosgraph_msgs/msg/Clock\n")
            self.assertEqual({"/stereo/left/image", "/clock"}, topics.bag_topics(Path(temp)))


class ReplayContractTest(unittest.TestCase):
    def test_the_flight_records_on_request_and_stops_the_recorder_first(self) -> None:
        evidence = (REPOSITORY / "scripts/runtime_evidence_runtime.sh").read_text(encoding="utf-8")
        self.assertIn('if bool_is_true "${RECORD_STACK_BAG:-false}"; then', evidence)
        self.assertIn("stack_bag_topics.py\" record", evidence)
        self.assertIn('--qos-profile-overrides-path "${repo_root}/scripts/stack_bag_qos.yaml"', evidence)
        self.assertIn("/drone_city_nav/mission_events:\n  reliability: best_effort",
                      (REPOSITORY / "scripts/stack_bag_qos.yaml").read_text(encoding="utf-8"))
        # The sample-by-sample streams keep a deep history at the recorder (r2939: a sample of the rest second lost).
        for stream in ("/fmu/out/sensor_combined", "/fmu/out/sensor_combined/relayed", "/fmu/out/vehicle_attitude",
                       "/barometer/air_pressure", "/magnetometer/magnetic_field"):
            self.assertIn(f"{stream}:\n  reliability: best_effort\n  durability: volatile\n  history: keep_last\n"
                          "  depth: 1000\n", (REPOSITORY / "scripts/stack_bag_qos.yaml").read_text(encoding="utf-8"))
        self.assertIn("RECORD_STACK_BAG \\\n", evidence)
        self.assertIn("stop_stack_bag_recorder() {", evidence)
        runner = (REPOSITORY / "scripts/run_drone_nav_sim.sh").read_text(encoding="utf-8")
        self.assertIn("  trap - EXIT INT TERM\n  stop_stack_bag_recorder\n", runner)
        self.assertIn('printf \'%s\\n\' "${ros_launch_args[@]}" > "${runtime_artifact_dir}/ros_launch_args.txt"', runner)
        container = (REPOSITORY / "scripts/container_run.sh").read_text(encoding="utf-8")
        self.assertIn("  RECORD_STACK_BAG\n", container)
        self.assertIn("ros_launch_args+=(estimator_frame_log:=true bridge_clock:=false)", runner)
        launch = (REPOSITORY / "drone_city_nav/launch/city_nav.launch.py").read_text(encoding="utf-8")
        self.assertIn('visual_inertial_overrides["frame_log"] = True', launch)
        self.assertIn("--use-sim-time --qos-profile-overrides-path", evidence)
        # The pair's frames reach the recorder through shared memory (r2874 lost 14 percent over UDP).
        self.assertIn("--env FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/docker/fastdds_profiles.xml", container)
        self.assertIn("host) namespace_args=(--network host --ipc host) ;;", container)
        profiles = (REPOSITORY / "docker/fastdds_profiles.xml").read_text(encoding="utf-8")
        self.assertIn("<maxMessageSize>16777216</maxMessageSize>", profiles)
        self.assertIn('is_default_profile="true"', profiles)

    def test_the_stereo_estimator_registers_its_depth_on_the_frames_grid(self) -> None:
        # Roadmap item 36: a depth frame is registered by the frame thread after the frame a stated time ahead of
        # it, which waits for it; registered as it arrived, the map's frame stepped apart in a flight and its replay
        # (r2936). The registrations fall on the clock's periods.
        node = (REPOSITORY / "drone_city_nav/src/visual_inertial_odometry_node_class.hpp").read_text(encoding="utf-8")
        self.assertIn("      onPair(pair);\n      takeDepthUpTo(pair.stamp_ns - kDepthBehindNs);\n", node)
        self.assertIn("last_depth_stamp_ns_ >= stamp_ns - kDepthBehindNs", node)
        depth = (REPOSITORY / "drone_city_nav/src/visual_inertial_odometry_node_map.cpp").read_text(encoding="utf-8")
        self.assertIn("pending_depth_.push_back(DepthFrame{stamp_ns, std::move(points_body)});", depth)
        registration = (REPOSITORY / "drone_city_nav/src/stereo_map_registration.cpp").read_text(encoding="utf-8")
        self.assertIn("last_registration_ns_ / kMapRegistrationPeriodNs", registration)
        self.assertNotIn("stamp_ns - last_registration_ns_ >= kMapRegistrationPeriodNs", registration)

    def test_the_launch_runs_the_stack_without_gazebo(self) -> None:
        launch = (REPOSITORY / "drone_city_nav/launch/city_nav.launch.py").read_text(encoding="utf-8")
        self.assertIn('executable="gazebo_stereo_depth_node" if gazebo else "stereo_depth_node"', launch)
        self.assertIn("] if gazebo else []", launch)
        self.assertIn("gazebo=gazebo_bridge_enabled,", launch)
        self.assertIn('if gazebo_bridge_enabled and navigation_sensors == "lidar":', launch)
        replay = (REPOSITORY / "tools/replay_stack.sh").read_text(encoding="utf-8")
        self.assertIn('enable_gazebo_bridge:=false', replay)
        self.assertIn("stack_bag_topics.py inputs", replay)
        self.assertIn("replay_compare.py", replay)
        self.assertIn("--clock 250", replay)
        # The player's publishers stand before the first message (r2938: the stack lost the bag's first 0.3 s).
        self.assertIn("--delay 5 --topics", replay)

    def test_a_replay_records_anew(self) -> None:
        # The recorder refuses an output directory that exists: without the removal every replay after a run's
        # first compared the flight with that first replay's record.
        replay = (REPOSITORY / "tools/replay_stack.sh").read_text(encoding="utf-8")
        self.assertLess(replay.index('rm -rf "$out/replay_bag"'), replay.index('-o "$out/replay_bag"'))

    def test_the_kept_bags_replay_as_a_gate(self) -> None:
        # The owner's decision of 2026-11-05 (roadmap item 36): the stack's determinism is the replay's contract, and
        # the kept bags replay as a gate after a change to the estimators, the memory or the planner's input path.
        replay = (REPOSITORY / "tools/replay_stack.sh").read_text(encoding="utf-8")
        self.assertIn('if [[ -d "$1/stack_bag" ]]; then dir=${1%/}; run=$(basename "$dir"); else run=$1; dir="log/runs/$run"; fi',
                      replay)
        self.assertIn('if [[ -z "$rate" ]]; then if [[ "$navigation" == lidar ]]; then rate=1.0; else rate=0.8; fi; fi',
                      replay)
        self.assertTrue(replay.rstrip().endswith("grep -q '^REPLAY PASS$' \"$out/compare.txt\""), "the exit status is the verdict")
        # A bag behind a link to another disk is mounted for the replay: the container holds the repository alone.
        self.assertIn('if [[ "$real" != "$(pwd)/"* ]]; then export DATASETS_DIR="${real%/*}"; inner="/datasets/${real##*/}"; fi',
                      replay)
        # A kept bag's variants (the loop closures acted on, measured, off) lie beside it and link its bag.
        variant = (REPOSITORY / "tools/replay_variant.sh").read_text(encoding="utf-8")
        self.assertIn('source=${1%/}; run=$(basename "$source"); dir=${source}_${variant}', variant)
        self.assertIn('closure_act | closure_measure | closure_off) echo "loop_closure:=${variant#closure_}"', variant)
        # The true poses beside the bag: the replay's comparison prints each estimate's error against them.
        self.assertIn('truth=(); [[ -f "$dir/gz_pose.csv" ]] && truth=("$dir/gz_pose.csv")', replay)
        self.assertIn('[[ ! -f "$source/gz_pose.csv" ]] || cp "$source/gz_pose.csv" "$dir/gz_pose.csv"', variant)
        gates = (REPOSITORY / "tools/gates.sh").read_text(encoding="utf-8")
        # The gate compiles what differs from HEAD itself: a warning of an earlier build is not in its log otherwise.
        self.assertIn('while IFS= read -r source; do [[ -f "$source" ]] && touch "$source"; done\n(setsid bash -c '
                      '"./scripts/dev_shell.sh', gates)
        self.assertIn('if [[ "${1:-}" == "--replay" ]]; then', gates)
        self.assertIn("kept=(log/tools/replay/regression/*/)", gates)
        self.assertIn('./tools/replay_stack.sh "${dir%/}" || X=1', gates)
        self.assertIn("no kept bag under log/tools/replay/regression/", gates)


class Stamped:
    def __init__(self, sec: int, nanosec: int, x: float, y: float, z: float) -> None:
        self.header = type("Header", (), {})()
        self.header.stamp = type("Stamp", (), {"sec": sec, "nanosec": nanosec})()
        self.pose = type("Pose", (), {})()
        self.pose.position = type("Point", (), {"x": x, "y": y, "z": z})()


class BagImuLossesTest(unittest.TestCase):
    def test_a_step_longer_than_the_period_is_a_sample_the_bag_lacks(self) -> None:
        raw = [4000 * k for k in range(200) if k != 120]
        relayed = [4000 * k + 700 for k in range(200)]
        self.assertEqual([(4000 * 119, 8000, 99, 100)], imu_losses.losses(raw, relayed))
        self.assertEqual([], imu_losses.losses([4000 * k for k in range(200)], relayed))

    def test_the_bag_tools_are_recorded(self) -> None:
        readme = (REPOSITORY / "tools/README.md").read_text(encoding="utf-8")
        self.assertIn("| `bag_imu_losses.py` |", readme)
        self.assertIn("| `replay_first_poses.py` |", readme)


class ReplayCompareTest(unittest.TestCase):
    def test_the_poses_match_by_stamp_and_the_distance_is_judged_at_p95(self) -> None:
        flight = [(b"", Stamped(1, k, 0.0, 0.0, 0.0)) for k in range(100)]
        replay = [(b"", Stamped(1, k, 0.0, 0.0, 0.0)) for k in range(5, 105)]
        line, ok = compare.compare_poses(flight, replay)
        self.assertTrue(ok)
        self.assertIn("unmatched flight 5 replay 5", line)
        self.assertIn("the replay's estimate begins at 1.000 s, the flight's at 1.000 s", line)
        replay = [(b"", Stamped(1, k, 0.1 if k >= 90 else 0.0, 0.0, 0.0)) for k in range(100)]
        line, ok = compare.compare_poses(flight, replay)
        self.assertFalse(ok)
        self.assertIn("max 0.100", line)
        self.assertNotIn("begins at", line)
        self.assertNotIn("begins at", compare.compare_poses(flight[5:], flight)[0], "the recorder's late start")
        replay = [(b"", Stamped(1, k, 0.1 if k >= 96 else 0.0, 0.0, 0.0)) for k in range(100)]
        self.assertTrue(compare.compare_poses(flight, replay)[1], "four of a hundred beyond: p95 within")

    def test_the_setpoints_match_by_the_nearest_tick_and_compare_their_fields(self) -> None:
        def setpoint(stamp_us: int, x: float, vx: float, yaw: float = 0.0):
            return (b"", type("S", (), {"timestamp": stamp_us, "position": [x, 0.0, math.nan],
                                        "velocity": [vx, math.nan, math.nan], "yaw": yaw})())
        # The replay's ticks 3 ms off the flight's: matched within 9 ms, one replay setpoint a flight one.
        flight = [setpoint(20_000 * k, 1.0, 0.5) for k in range(10)]
        replay = [setpoint(20_000 * k + 3_000, 1.0, 0.5) for k in range(9)] + [setpoint(20_000 * 9 + 3_000, 1.5, 0.5)]
        line = compare.compare_setpoints(flight, replay)
        self.assertIn("9 of 10 matched setpoints equal in position, velocity and yaw (90.0 percent)", line)
        self.assertIn("max 0.500 m", line)
        far = [setpoint(20_000 * k + 10_000, 1.0, 0.5) for k in range(10)]
        self.assertIn("no matched setpoints", compare.compare_setpoints(flight, far))
        self.assertEqual(math.inf, compare.yaw_difference(math.nan, 0.5))
        self.assertAlmostEqual(2 * math.pi - 6.2, compare.yaw_difference(3.1, -3.1), places=6)
        self.assertEqual(math.inf, compare.vector_difference([math.nan, 1.0], [0.0, 1.0]))

    def test_the_events_name_the_first_difference(self) -> None:
        self.assertEqual("3 events, the same in order", compare.compare_events(["a", "b", "c"], ["a", "b", "c"]))
        self.assertIn("event 2 differs", compare.compare_events(["a", "b"], ["a", "c"]))
        self.assertIn("then the flight has 3 and the replay 2", compare.compare_events(["a", "b", "c"], ["a", "b"]))



class RecorderBeforeTheStackTest(unittest.TestCase):
    def test_the_clock_is_bridged_before_the_recorder_and_once(self) -> None:
        # The recorder subscribes to nothing until it has seen /clock: a clock that came up with the stack's launch
        # left the bag without the stack's first second (r4299, specification K62).
        capture = (REPOSITORY / "scripts/runtime_evidence_runtime.sh").read_text(encoding="utf-8")
        bridge = capture.index('parameter_bridge "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"')
        recorder = capture.index("ros2 bag record -s mcap")
        self.assertLess(bridge, recorder)
        self.assertIn("Subscribed to topic '/fmu/out/sensor_combined'", capture)
        flight = (REPOSITORY / "scripts/run_drone_nav_sim.sh").read_text(encoding="utf-8")
        self.assertIn("ros_launch_args+=(estimator_frame_log:=true bridge_clock:=false)", flight)
        launch = (REPOSITORY / "drone_city_nav/launch/city_nav.launch.py").read_text(encoding="utf-8")
        self.assertIn("simulation_bridge_without_clock", launch)
        self.assertEqual(1, launch.count('"/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"'))
        arguments = (REPOSITORY / "drone_city_nav/launch/launch_arguments.py").read_text(encoding="utf-8")
        self.assertIn('"bridge_clock"', arguments)

    def test_the_image_source_holds_its_frames_until_the_recorder_listens(self) -> None:
        # The stack takes a frame inside the source's process the moment it is published and the recorder subscribes
        # a second after the topic appears: the bag began after the stack's first depth frames (r4316). With the
        # frame record on the source publishes nothing until every topic of its has a subscriber outside the
        # process, and the gain the depth node reads is recorded with the frames.
        source = (REPOSITORY / "drone_city_nav/src/gazebo_stereo_depth_main.cpp").read_text(encoding="utf-8")
        self.assertIn('released_{!declare_parameter<bool>("frame_log", false)}', source)
        self.assertIn("publisher->get_intra_process_subscription_count()", source)
        self.assertEqual(4, source.count("if (!released()) {"))
        self.assertEqual(5, source.count("publishers_.push_back("))
        self.assertIn("/stereo/left/gain", topics.inputs("stereo_tof", "stereo_tof"))

if __name__ == "__main__":
    unittest.main()
