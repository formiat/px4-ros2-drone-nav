from __future__ import annotations

import importlib.util
import math
import re
import sys
import tempfile
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPOSITORY / "scripts"))

import evaluation_overlay as overlay  # noqa: E402
import record_flight_video as recorder  # noqa: E402
import recording_view_relay as relay  # noqa: E402
import rviz_recording_view as views  # noqa: E402


class RecordingCommandsTest(unittest.TestCase):
    SIZES = {"world": (854, 962), "follow": (820, 924), "top": (820, 924)}

    def test_the_flight_stores_three_raw_streams_and_joins_nothing(self) -> None:
        command = recorder.capture_command(
            self.SIZES, Path("log/runs/r1"),
            {name: Path(f"{name}.mkv") for name in recorder.SOURCES})
        text = " ".join(command)
        self.assertEqual(3, command.count("rawvideo"))
        self.assertIn("-video_size 854x962 -framerate 24 -i log/runs/r1/capture_world.bgra", text)
        self.assertIn("-video_size 820x924 -framerate 15 -i log/runs/r1/capture_top.bgra", text)
        # Whatever the host computes beside a flight slows the simulator:
        # no filter, and the GPU's encoder.
        self.assertNotIn("-filter_complex", command)
        self.assertEqual(3, command.count("h264_nvenc"))

    def test_the_split_picture_is_the_world_left_and_the_view_right(self) -> None:
        # Each window's frames are decoded up to the flight's end, where its
        # clock ends (the world window lives on after the launch's shutdown,
        # r1179), as halves the right way up, and the recording is written
        # from the split pictures at the frame rate.
        decode = recorder.decode_command(Path("w.mkv"), 600.0)
        self.assertEqual(["-t", "600.000", "-i", "w.mkv", "-vf", "vflip,scale=960:1080"],
                         decode[decode.index("-t"):decode.index("-t") + 6])
        self.assertNotIn("-ss", decode)
        encode = recorder.encode_command(Path("out.mp4"))
        self.assertIn("-video_size 1920x1080 -framerate 24 -i -", " ".join(encode))
        self.assertEqual("out.mp4", encode[-1])

    def test_every_frame_shows_its_own_moment_of_the_flight(self) -> None:
        # The owner's rule of 2026-10-08: a second of the recording is a
        # second of the flight at every moment, no frame further than half
        # a second from its moment. The host holds the simulator unevenly:
        # here a flight at a half for twenty wall seconds, at a quarter for
        # the next twenty, 24 frames a wall second. One pace over the whole
        # (r1179) put frames 6.9 s from their moment.
        clock = ([(1000.0 + 0.1 * step, 50.0 + 0.05 * step, 0.0, 0.0, 5.0)
                  for step in range(200)] +
                 [(1020.0 + 0.1 * step, 60.0 + 0.025 * step, 0.0, 0.0, 5.0)
                  for step in range(201)])
        table, offset = recorder.frame_table(clock, 1000.0, 24, 50.0, 15.0)
        self.assertEqual(15 * 24, len(table))
        # Ten seconds of flight at a half are twenty wall seconds, 480
        # frames; the next five at a quarter are twenty wall seconds too:
        # the table doubles its stride where the simulator slowed.
        self.assertEqual(0, table[0])
        self.assertEqual(240, table[5 * 24])
        self.assertEqual(480, table[10 * 24])
        # The last frame, 14.96 s of flight: 19.83 wall seconds at a quarter.
        self.assertEqual(956, table[-1])
        self.assertTrue(all(b >= a for a, b in zip(table, table[1:])))
        # A frame comes every 1/24 wall second, 1/6 flight second at a
        # quarter: no frame further than that from its moment.
        self.assertLess(offset, 1.0 / 6.0 + 1.0e-6)
        self.assertLess(offset, recorder.MAXIMUM_FRAME_OFFSET_S)

    CLOCK = [(1000.0 + 0.1 * step, 50.0 + 0.05 * step, 0.2 * min(step, 300), 0.0, 5.0)
             for step in range(601)]

    def test_the_recording_ends_with_the_missions_result(self) -> None:
        # The pose record goes on while the launch winds down (r1194: 3.2 s
        # after the result, the nodes gone and RViz's clouds with them).
        import tempfile
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            self.assertEqual(2000.0, recorder.flight_end_wall_s(run, 2000.0))
            (run / "ros_drone_nav.log").write_text(
                "[mission_monitor_node-8] [ERROR] [1990.250000000] [mission_monitor_node]: "
                "MISSION_RESULT success=false reason='vehicle_landed'\n")
            self.assertAlmostEqual(1990.75, recorder.flight_end_wall_s(run, 2000.0))
            self.assertEqual(1985.0, recorder.flight_end_wall_s(run, 1985.0))

    def test_the_frames_are_timed_by_the_simulation_clock(self) -> None:
        # Sixty wall seconds of a flight slowed to a half are thirty of flight.
        self.assertAlmostEqual(50.0, recorder.simulation_time_at(self.CLOCK, 1000.0))
        self.assertAlmostEqual(65.0, recorder.simulation_time_at(self.CLOCK, 1030.0))
        self.assertAlmostEqual(80.0, recorder.simulation_time_at(self.CLOCK, 2000.0))

    def test_the_slideshow_is_looked_for_where_the_vehicle_moves(self) -> None:
        # 4 m/s for fifteen simulation seconds, then a hover.
        self.assertEqual([0.0, 5.0, 10.0], recorder.moving_windows(self.CLOCK, 50.0, 80.0))

    def test_a_different_frame_is_read_at_the_dark_pictures_scale(self) -> None:
        # The dark hall's world half (roadmap item 29) changes slowly: at the
        # 400/200 the rule was written with it showed 1.2 to 3.6 different
        # frames a second while its window redrew at its rate (r1488); at
        # 100/50, 10 to 13, a still picture 0 and an Urban flight 24.
        self.assertEqual("hi=100:lo=50", recorder.DECIMATE_THRESHOLDS)
        source = (REPOSITORY / "scripts/record_flight_video.py").read_text()
        self.assertIn("mpdecimate={DECIMATE_THRESHOLDS}", source)

    def test_a_black_or_still_or_short_recording_is_not_one(self) -> None:
        good = {"width": 1920, "height": 1080, "duration_s": 200.4}
        picture = {"readable": True, "world_brightness": 5.0, "rviz_brightness": 40.0,
                   "change": 12.0}
        still = {"world": 0.0, "follow": 0.01}
        distinct = {"world": 19.0, "RViz": 14.0}
        self.assertEqual([], recorder.verdict(good, picture, 200.0, still, distinct, 0.07))
        # Shorter than a minute, or off the flight's clock by more than a second.
        self.assertTrue(recorder.verdict({**good, "duration_s": 37.0}, picture, 37.0, still,
                                         distinct, 0.07))
        self.assertTrue(recorder.verdict({**good, "duration_s": 206.0}, picture, 200.0, still,
                                         distinct, 0.07))
        # Or with a frame further than half a second from its moment.
        self.assertTrue(recorder.verdict(good, picture, 200.0, still, distinct, 0.6))
        self.assertTrue(recorder.verdict(good, {**picture, "rviz_brightness": 1.0}, 200.0,
                                         still, distinct, 0.07))
        self.assertTrue(recorder.verdict(good, {**picture, "change": 0.0}, 200.0, still,
                                         distinct, 0.07))
        self.assertTrue(recorder.verdict({**good, "width": 1280}, picture, 200.0, still,
                                         distinct, 0.07))
        # The world's half may be all but black: the location has no light.
        self.assertEqual([], recorder.verdict(good, {**picture, "world_brightness": 0.5},
                                              200.0, still, distinct, 0.07))
        # A window that stood still, or a half that showed one frame a second
        # while the vehicle moved, is a slideshow (r1030 to r1058).
        self.assertTrue(recorder.verdict(good, picture, 200.0, {**still, "world": 0.9},
                                         distinct, 0.07))
        self.assertTrue(recorder.verdict(good, picture, 200.0, still,
                                         {**distinct, "world": 1.0}, 0.07))

    def test_the_redraws_of_a_window_are_read_second_by_second(self) -> None:
        import tempfile
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            (run / "capture_world.bgra.rate").write_text("100 24\n101 24\n103 1\n104 24\n")
            # The second with no line is a second with no redraw.
            self.assertEqual([24, 0, 1], recorder.redraws(run, "world", 100.2, 104.0))
            self.assertEqual([], recorder.redraws(run, "top", 100.2, 104.0))


class RecordingViewsTest(unittest.TestCase):
    def test_the_views_keep_the_displays_and_lose_the_panels(self) -> None:
        for name, view in (("city_nav_debug.rviz", "follow"),
                           ("city_nav_debug_top_down.rviz", "top")):
            source = (REPOSITORY / "drone_city_nav" / "rviz" / name).read_text()
            made = views.recording_view(source, view)
            self.assertTrue(made.startswith("Panels: []\n"))
            self.assertIn("Hide Left Dock: true", made)
            self.assertIn("Frame Rate: 15", made)
            self.assertEqual(source.count("Class: rviz_default_plugins/PointCloud2"),
                             made.count("Class: rviz_default_plugins/PointCloud2"))

    def test_the_top_view_follows_the_vehicle(self) -> None:
        source = (REPOSITORY / "drone_city_nav/rviz/city_nav_debug_top_down.rviz").read_text()
        current = views.recording_view(source, "top").split("    Current:\n", 1)[1]
        self.assertIn("Target Frame: drone_follow", current.split("    Saved:")[0])
        self.assertIn("Distance: 50", current)
        # The debugging configurations stay as they are.
        self.assertIn("Target Frame: gazebo_map", source)

    def test_the_view_from_behind_stands_on_the_line_of_the_world_s_camera(self) -> None:
        source = (REPOSITORY / "drone_city_nav/rviz/city_nav_debug.rviz").read_text()
        current = views.recording_view(source, "behind", 21.0).split("    Current:\n", 1)[1]
        current = current.split("    Saved:")[0]
        self.assertIn("Class: rviz_default_plugins/ThirdPersonFollower", current)
        self.assertIn("Target Frame: recording_follow", current)
        value = {name: float(number)
                 for name, number in re.findall(r"(?m)^ +(Distance|Pitch|Yaw|X|Z): ([-\d.]+)", current)}
        self.assertEqual(21.0, value["Distance"])
        # RViz's follower: the camera at the distance from the focal point, at the yaw and the pitch, lifted
        # by a fifth of the distance along its own up.
        yaw, pitch = value["Yaw"], value["Pitch"]
        camera = (value["X"] + 21.0 * math.cos(yaw) * math.cos(pitch)
                  - 0.2 * 21.0 * math.cos(yaw) * math.sin(pitch),
                  value["Z"] + 21.0 * math.sin(pitch) + 0.2 * 21.0 * math.cos(pitch))
        # The Gazebo window's camera stands 7 m behind the vehicle and 3.5 m above it: the view stands on
        # the same line, 21 m from the vehicle, which is then in the middle of its picture.
        share = 21.0 / math.hypot(7.0, 3.5)
        self.assertAlmostEqual(-7.0 * share, camera[0], places=2)
        self.assertAlmostEqual(3.5 * share, camera[1], places=2)
        runtime = (REPOSITORY / "scripts/render_flight_runtime.sh").read_text()
        self.assertIn('"${world}" "${model}" "-7 0 3.5" 60', runtime)
        # The debugging configuration and a live recording keep the orbit that does not turn.
        self.assertIn("Class: rviz_default_plugins/Orbit", views.recording_view(source, "follow"))

    def test_the_first_person_view_stands_over_the_vehicle_and_draws_no_marker_of_it(self) -> None:
        source = (REPOSITORY / "drone_city_nav/rviz/city_nav_debug.rviz").read_text()
        made = views.recording_view(source, "first-person")
        current = made.split("    Current:\n", 1)[1].split("    Saved:")[0]
        self.assertIn("Class: rviz_default_plugins/ThirdPersonFollower", current)
        self.assertIn("Target Frame: recording_follow", current)
        value = {name: float(number)
                 for name, number in re.findall(r"(?m)^ +(Distance|Pitch|X|Z): ([-\d.]+)", current)}
        # Level, behind the vehicle on its heading, drawing nothing nearer than the vehicle: RViz's lens
        # cannot be set and at the vehicle's place shows a fifth of the camera's picture, enlarged. The eye
        # a little over the vehicle's place: the plan's ribbons begin at that place.
        self.assertEqual(0.0, value["Pitch"])
        self.assertEqual(views.FIRST_PERSON_DISTANCE_M, value["Distance"])
        self.assertIn(f"Near Clip Distance: {value['Distance']:g}\n", current)
        self.assertAlmostEqual(views.FIRST_PERSON_EYE_UP_M, value["Z"] + 0.2 * value["Distance"])
        self.assertGreaterEqual(views.FIRST_PERSON_EYE_UP_M, 0.3)
        # Four metres ahead of the vehicle the picture is at least two thirds as wide as the camera's
        # (120 degrees; the recording's half is 878 by 988 at RViz's 45 degrees of height).
        half_width = math.tan(math.radians(22.5)) * 878.0 / 988.0
        self.assertGreater((value["Distance"] + 4.0) * half_width, 4.0 * math.tan(math.radians(60.0)) * 2 / 3)
        self.assertIn("Enabled: false\n      Name: Drone\n", made)
        # From inside, the memory is drawn as its voxels; from behind and in debugging, as points.
        behind = views.recording_view(source, "behind")
        self.assertIn("Enabled: true\n      Name: Drone\n", behind)
        self.assertIn("Near Clip Distance: 0.01\n", behind)
        for name in views.MEMORY_DISPLAYS:
            display = made.split(f"      Name: {name}\n", 1)[1].split("    - ", 1)[0]
            self.assertIn("Size (m): 0.25\n      Style: Boxes\n", display)
            self.assertIn("Style: Points", behind.split(f"      Name: {name}\n", 1)[1].split("    - ", 1)[0])
        # The truth's sphere would stand in the view's own eye.
        relay_source = (REPOSITORY / "scripts/recording_view_relay.py").read_text()
        self.assertIn('if view == "first-person":\n            message.markers = '
                      "[made for made in message.markers if made.type != Marker.SPHERE]", relay_source)

    def test_the_followed_frame_takes_the_heading_of_the_camera_s_line_of_sight(self) -> None:
        self.assertAlmostEqual(0.0, relay.heading_rad(1.0, 0.0, 0.0, 0.0))
        # Turned a quarter to the left and looking 30 degrees down.
        half_yaw, half_pitch = math.pi / 4.0, math.radians(15.0)
        self.assertAlmostEqual(math.pi / 2.0, relay.heading_rad(
            math.cos(half_yaw) * math.cos(half_pitch), -math.sin(half_yaw) * math.sin(half_pitch),
            math.cos(half_yaw) * math.sin(half_pitch), math.sin(half_yaw) * math.cos(half_pitch)))

    def test_the_overlay_s_words_keep_their_places_of_the_picture(self) -> None:
        yaw, pitch, distance = overlay.VIEWS["follow"]
        vehicle = (10.0, -4.0, 6.0)
        lines = {shares: tuple(v + o for v, o in zip(
            vehicle, overlay.corner_offset(yaw, pitch, distance, *shares)))
                 for shares in (relay.FIRST_LINE_SHARES, (-0.2, 0.78))}
        for view in (("behind", 7.8), ("behind", 21.0), ("first-person",)):
            view_distance, view_pitch, up_m, near_m = views.follower_geometry(*view)
            axes = relay.camera_axes(relay.VIEW_YAW_RAD, view_pitch)
            # Before everything the view draws.
            depth_m = relay.words_depth_m(near_m)
            self.assertGreater(depth_m, near_m)
            half_height = depth_m * math.tan(overlay.FIELD_OF_VIEW_RAD / 2.0)
            for shares, point in lines.items():
                place, scale = relay.view_place(point, lines[relay.FIRST_LINE_SHARES], view_distance,
                                                view_pitch, up_m, depth_m)
                # From the view's camera, which stands view_distance from the point it looks at, towards
                # itself; the point is up_m over the vehicle.
                from_camera = [p - view_distance * t - lift
                               for p, t, lift in zip(place, axes[2], (0.0, 0.0, up_m))]
                right, up, towards = (sum(a * b for a, b in zip(from_camera, axis)) for axis in axes)
                self.assertAlmostEqual(shares[0] * half_height * overlay.WINDOW_ASPECT, right)
                self.assertAlmostEqual(shares[1] * half_height, up)
                self.assertAlmostEqual(-depth_m, towards)
                self.assertAlmostEqual(depth_m / distance, scale)
        # The first line's place is the overlay's own.
        self.assertIn("(0, text, TEXT_HEIGHT_M, %s, %s, color)" % relay.FIRST_LINE_SHARES,
                      (REPOSITORY / "scripts/evaluation_overlay.py").read_text())


class RecordingRuntimeContractTest(unittest.TestCase):
    def test_a_recorded_flight_is_the_headless_one_with_its_pictures(self) -> None:
        runner = (REPOSITORY / "scripts/run_drone_nav_sim.sh").read_text()
        runtime = (REPOSITORY / "scripts/video_recording_runtime.sh").read_text()
        self.assertIn('record_video="$(normalize_bool "${RECORD_VIDEO:-false}")"', runner)
        for call in ("prepare_video_recording", "recorded_gazebo_gui", "recorded_top_view"):
            self.assertIn(call, runner)
            self.assertIn(f"{call}() {{", runtime)
        # Passed only by a recorded flight: an empty launch argument is
        # malformed and no flight starts (r1019).
        self.assertIn('ros_launch_args+=(rviz_environment:="${recording_rviz_environment}")',
                      runner)
        self.assertNotIn('\n    rviz_environment:=', runner)
        self.assertIn("gazebo_gui_recording.config", runtime)
        self.assertIn("frame_pace_shim.c", runtime)
        # The Gazebo window never waits for a blank screen to present a frame.
        self.assertIn("__GL_SYNC_TO_VBLANK=0 vblank_mode=0", runtime)
        self.assertIn(".rate", (REPOSITORY / "scripts/frame_pace_shim.c").read_text())
        # The carried light has no gizmo for the window to draw (r1041, r1057).
        rig = (REPOSITORY / "drone_city_nav/models/stereo_tof_v1/model.sdf").read_text()
        light = rig.split('<light name="carried_light"', 1)[1].split("</light>", 1)[0]
        self.assertIn("<visualize>false</visualize>", light)
        self.assertNotIn("visualize_visual",
                         (REPOSITORY / "scripts/carried_light.py").read_text())
        for view in ("world", "follow", "top"):
            self.assertIn(f"capture_{view}.bgra", runtime.replace("${view}", view))
        self.assertIn("  RECORD_VIDEO\n", (REPOSITORY / "scripts/container_run.sh").read_text())
        launch = (REPOSITORY / "drone_city_nav/launch/city_nav.launch.py").read_text()
        self.assertIn('"rviz_environment"', launch)

    def test_the_gazebo_window_holds_the_scene_alone_and_no_light(self) -> None:
        config = (REPOSITORY / "drone_city_nav/config/gazebo_gui_recording.config").read_text()
        self.assertEqual(3, config.count("<plugin "))
        for plugin in ("MinimalScene", "GzSceneManager", "CameraTracking"):
            self.assertIn(f'filename="{plugin}"', config)
        # The location's own light never comes back (specification A10).
        self.assertIn("<ambient_light>0 0 0</ambient_light>", config)

    def test_no_production_source_knows_of_the_recording(self) -> None:
        production = REPOSITORY / "drone_city_nav"
        for folder in ("src", "include"):
            for path in (production / folder).rglob("*"):
                if path.suffix in {".cpp", ".hpp"}:
                    text = path.read_text(errors="ignore")
                    self.assertNotIn("RECORD_VIDEO", text, str(path))
                    self.assertNotIn("FRAME_CAPTURE", text, str(path))

    def test_the_batch_flies_every_scenario_round_robin(self) -> None:
        batch = (REPOSITORY / "tools/record_batch.sh").read_text()
        for scenario in ("point-to-point", "light-lost", "light-failure", "low-battery"):
            self.assertIn(f'"{scenario}"', batch)
        # The long flight to B and back and the goal-outside flight are set
        # aside (the owner, 2026-10-08): not in the batch, refused by the
        # flight without the owner's word.
        flight = (REPOSITORY / "tools/record_flight.sh").read_text()
        for scenario in ("long-failures", "return-home"):
            self.assertNotIn(f'"{scenario}"', batch)
            self.assertIn(f'{scenario}) [ "${{FLY_SET_ASIDE:-0}}" = 1 ] ||', flight)
        self.assertLess(batch.index('for pass in'), batch.index('for scenario in "${scenarios[@]}"'))
        # A lidar flight is not recorded (specification A11).
        self.assertNotIn("lidar", batch)
        flight = (REPOSITORY / "tools/record_flight.sh").read_text()
        self.assertIn("RECORD_VIDEO=1", flight)
        self.assertIn("gnome-session-inhibit --inhibit idle", flight)


class RenderedFlightTest(unittest.TestCase):
    """Part 6 of the technical-debt goal: the pictures drawn after the flight."""

    def test_the_replay_moves_the_model_in_the_sdf_frame(self) -> None:
        # The true pose record holds the map frame; a held-out world's SDF
        # frame sits off it (finals: 6.5, -233, -37.5), and the replay adds
        # the canonical world's offset back (r2789: the model replayed 233 m
        # from the world's tunnel, the picture black).
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            "render_world_replay", REPOSITORY / "scripts/render_world_replay.py")
        replay = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(replay)
        directory = Path(tempfile.mkdtemp())
        (directory / "gz_pose.csv").write_text("1.0,73.75,296.25,20.99,1,0,0,0\n")
        poses = replay.true_poses(directory, (6.5, -233.0, -37.5))
        self.assertEqual((1.0, 80.25, 63.25, -16.51, 1.0, 0.0, 0.0, 0.0),
                         tuple(round(v, 2) for v in poses[0]))
        spec = importlib.util.spec_from_file_location(
            "render_flight_video", REPOSITORY / "scripts/render_flight_video.py")
        video = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(video)
        self.assertEqual((0.0, 0.0, 0.0), video.map_to_sdf_offset({}))
        self.assertEqual((6.5, -233.0, -37.5), video.map_to_sdf_offset({"effective_overrides": {
            "POINT_TO_POINT_SCENARIO_PATH":
                "drone_city_nav/config/finals_prize_round_world_07_point_to_point_scenario.json"}}))
        # The open sky's offset begins with a minus sign: passed with "=", or
        # argparse reads it as an option (r2791: "expected one argument").
        runtime = (REPOSITORY / "scripts/render_flight_runtime.sh").read_text()
        self.assertIn('--map-to-sdf-offset="${map_to_sdf_offset}"', runtime)
        tool = (REPOSITORY / "tools/render_flight.sh").read_text()
        self.assertIn('open-sky) target="sim-open-sky-point-to-point-headless"; export SMOKE_DURATION_S=', tool)

    def test_a_run_s_manifest_is_data_and_never_the_container_s_shell(self) -> None:
        # A run directory may come from elsewhere (a report, a fork). Its
        # manifest's world went unquoted into the text of `bash -lc` in a
        # privileged container with the repository mounted for writing
        # (reported privately on 2026-12-04): a path that held "; command"
        # ran the command. Every value is now an argument of its own.
        spec = importlib.util.spec_from_file_location(
            "render_flight_video", REPOSITORY / "scripts/render_flight_video.py")
        video = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(video)
        hostile = "worlds/x.sdf ; touch /workspace/scripts/owned ; #"
        prepare, runtime = video.container_commands(
            Path("log/runs/r1 $(id)"), hostile, 1.0, 2.0, 30.5, (6.5, -233.0, -37.5))
        for command in (prepare, runtime):
            self.assertEqual(["./scripts/container_run.sh", "bash", "-lc"], command[:3])
            # The shell's text names no value: it reads them as "$1" and "$@".
            self.assertNotIn("r1", command[3])
            self.assertNotIn("touch", command[3])
            self.assertEqual("bash", command[4])
        self.assertEqual(["/workspace/log/runs/r1 $(id)"], prepare[5:])
        self.assertEqual(["/workspace/log/runs/r1 $(id)", f"/workspace/{hostile}", "1.0", "2.000",
                          "30.500", "6.500000,-233.000000,-37.500000"], runtime[5:])
        # The world is a path inside the repository, as the writer records it.
        self.assertEqual("external/w/world.sdf",
                         video.world_path({"world": {"path": "external/w/world.sdf"}}))
        for refused in ({}, {"world": {}}, {"world": {"path": 7}}, {"world": {"path": ""}},
                        {"world": {"path": "/etc/passwd"}},
                        {"world": {"path": "external/../../outside.sdf"}}):
            with self.assertRaises(ValueError):
                video.world_path(refused)
        # A world that changed since the flight is rendered with a warning, never in silence.
        source = (REPOSITORY / "scripts/render_flight_video.py").read_text()
        self.assertIn('if sha256_file(Path(world_sdf)) != manifest["world"].get("sha256"):', source)
        self.assertIn("WARNING: {world_sdf} is not the file the flight flew in", source)
        # The manifest is read through the reader that checks its schema.
        directory = Path(tempfile.mkdtemp())
        (directory / "manifest.json").write_text('{"world": {"path": "x.sdf"}}')
        with self.assertRaises(ValueError):
            video.read_manifest(directory / "manifest.json")
        self.assertNotIn("json.loads((run_directory", (
            REPOSITORY / "scripts/render_flight_video.py").read_text())

    def test_a_rendered_flight_is_the_ordinary_one_with_no_window(self) -> None:
        tool = (REPOSITORY / "tools/render_flight.sh").read_text()
        for setting in ("RENDER_BAG=1", "ENABLE_RVIZ=true", "RVIZ_CONFIG_FILE=none",
                        "fly_until_valid.sh"):
            self.assertIn(setting, tool)
        self.assertNotIn("RECORD_VIDEO", tool)
        self.assertNotIn("REAL_TIME_FACTOR", tool)
        launch = (REPOSITORY / "drone_city_nav/launch/city_nav.launch.py").read_text()
        self.assertIn('rviz_config.perform(context) == "none"', launch)
        runtime = (REPOSITORY / "scripts/runtime_evidence_runtime.sh").read_text()
        self.assertIn('if bool_is_true "${RENDER_BAG:-false}"; then', runtime)
        self.assertIn("ros2 bag record --use-sim-time", runtime)

    def test_the_rviz_half_looks_from_behind_as_the_world_half_does(self) -> None:
        runtime = (REPOSITORY / "scripts/render_flight_runtime.sh").read_text()
        for line in ('scripts/recording_view_relay.py" "${rviz_view}" ${rviz_distance_m:+"${rviz_distance_m}"}',
                     'scripts/rviz_recording_view.py" "${rviz_view}"',
                     # Every recording is drawn in the first person unless the caller says otherwise
                     # (the owner, 2026-12-19).
                     "rviz_view=${7:-first-person}",
                     'rviz2 -d "${run_directory}/rviz_recording_turning.rviz"',
                     "--remap /evaluation/markers_follow:=/evaluation/flight_markers_follow"):
            self.assertIn(line, runtime)
        self.assertIn('${RVIZ_VIEW:+--rviz-view "$RVIZ_VIEW"} '
                      '${RVIZ_DISTANCE_M:+--rviz-distance-m "$RVIZ_DISTANCE_M"}',
                      (REPOSITORY / "tools/render_flight.sh").read_text())
        spec = importlib.util.spec_from_file_location(
            "render_flight_video", REPOSITORY / "scripts/render_flight_video.py")
        video = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(video)
        _, render = video.container_commands(Path("log/runs/r1"), "world.sdf", 1.0, 0.0, 60.0,
                                             (0.0, 0.0, 0.0), "behind", 21.0)
        self.assertEqual(["behind", "21"], render[-2:])
        _, render = video.container_commands(Path("log/runs/r1"), "world.sdf", 1.0, 0.0, 60.0,
                                             (0.0, 0.0, 0.0), "behind")
        self.assertEqual("behind", render[-1])
        _, render = video.container_commands(Path("log/runs/r1"), "world.sdf", 1.0, 0.0, 60.0,
                                             (0.0, 0.0, 0.0))
        self.assertEqual("0.000000,0.000000,0.000000", render[-1])
        self.assertIn('default="first-person"',
                      (REPOSITORY / "scripts/render_flight_video.py").read_text())
        # The frame is the recording's: of the simulator the relay reads its window's camera alone, and
        # nothing of the stack knows the frame.
        source = (REPOSITORY / "scripts/recording_view_relay.py").read_text()
        self.assertEqual(1, source.count("gazebo.subscribe("))
        self.assertIn('CAMERA_TOPIC = "/gui/camera/pose"', source)
        for folder in ("src", "include", "launch", "config"):
            for path in (REPOSITORY / "drone_city_nav" / folder).rglob("*"):
                if path.is_file():
                    self.assertNotIn("recording_follow", path.read_text(errors="ignore"), str(path))

    def test_the_vehicle_s_own_frame_is_kept_and_pasted_into_the_world_half(self) -> None:
        # The bag records the pair's left frame after the smoke relay, the
        # replay keeps it at half scale beside the windows, and the follow
        # view's world half carries the latest frame at each moment, half the
        # half's width in the lower right corner with a white border (the
        # owner, 2026-10-18: twice the earlier quarter).
        import numpy
        runtime = (REPOSITORY / "scripts/runtime_evidence_runtime.sh").read_text()
        self.assertIn("/stereo/left/image", runtime)
        render = (REPOSITORY / "scripts/render_flight_runtime.sh").read_text()
        self.assertIn("render_camera_frames.py", render)
        self.assertIn('camera_frames(run_directory / "render_camera") if view == "follow" else None',
                      (REPOSITORY / "scripts/render_flight_video.py").read_text())
        frames = [(10.0, Path("a"), 4, 3), (10.5, Path("b"), 4, 3), (11.0, Path("c"), 4, 3)]
        self.assertEqual(-1, recorder.camera_frame_at(frames, -1, 9.9))
        self.assertEqual(1, recorder.camera_frame_at(frames, -1, 10.7))
        self.assertEqual(2, recorder.camera_frame_at(frames, 1, 12.0))
        picture = numpy.zeros((recorder.HEIGHT, 2 * recorder.HALF_WIDTH, 3), dtype=numpy.uint8)
        frame = bytes(range(0, 256, 256 // 12))[:12]
        recorder.paste_inset(picture, frame, 4, 3)
        right = recorder.HALF_WIDTH - recorder.INSET_MARGIN
        bottom = recorder.HEIGHT - recorder.INSET_MARGIN
        height = recorder.INSET_WIDTH * 3 // 4
        self.assertEqual(255, picture[bottom, right, 0])  # the border
        self.assertEqual(frame[-1], picture[bottom - 1, right - 1, 0])  # the last pixel
        self.assertEqual(frame[0], picture[bottom - height, right - recorder.INSET_WIDTH, 0])
        self.assertEqual(0, picture[bottom - height - 10, right - recorder.INSET_WIDTH - 10, 0])
        self.assertEqual(0, picture[:, recorder.HALF_WIDTH:].max())  # the view half untouched
        import render_camera_frames as dumper
        self.assertEqual(recorder.HALF_WIDTH // 2, recorder.INSET_WIDTH)
        frame = bytes([10] * 16 + [30] * 16 + [50] * 32 + [90] * 64 + [130] * 128)
        data, width, height = dumper.reduced(frame, 16, 16)
        self.assertEqual((8, 8), (width, height))
        self.assertEqual(bytes([20] * 8 + [50] * 8), data[:16])  # each 2 x 2 block's mean
        self.assertNotIn("--smoke-zones", runtime)  # RViz shows no obstacle of the truth

    def test_the_replayed_world_draws_the_smoke_the_vehicle_cannot_see(self) -> None:
        import render_world_replay as replay

        sdf = replay.smoke_box_sdf(2, ((1.0, 2.0, 3.0), (4.0, 5.0, 6.0), 1.0))
        self.assertIn('<model name="smoke_zone_2">', sdf)
        self.assertIn("<pose>1.0 2.0 3.0 0 0 0</pose>", sdf)
        self.assertIn("<size>4.0 5.0 6.0</size>", sdf)
        self.assertNotIn("<collision", sdf)
        self.assertIn(f"<visibility_flags>{replay.SMOKE_VISIBILITY_FLAGS}</visibility_flags>", sdf)
        # The vehicle's cameras and lidar render no visual on that layer.
        for model in ("stereo_tof_v1", "lidar_3d_v1"):
            text = (REPOSITORY / "drone_city_nav/models" / model / "model.sdf").read_text()
            for mask in re.findall(r"<visibility_mask>(\d+)</visibility_mask>", text):
                self.assertEqual(0, int(mask) & replay.SMOKE_VISIBILITY_FLAGS, model)
        self.assertIn("<transparency>0.61</transparency>", sdf)  # 1/m: 0.39 opaque
        self.assertIn("<emissive>0.22 0.22 0.23 1</emissive>", sdf)  # 1/m: a glow of 0.1 + 0.3 x 0.39

    def test_the_world_is_replayed_through_the_true_poses_and_the_light(self) -> None:
        import render_world_replay as replay

        poses = [(10.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0),
                 (11.0, 2.0, 4.0, 3.0, 0.0, 0.0, 0.0, 1.0)]
        times = [pose[0] for pose in poses]
        self.assertEqual(replay.pose_at(poses, times, 10.25), (0.5, 1.0, 1.5, 1.0, 0.0, 0.0, 0.0))
        self.assertEqual(replay.pose_at(poses, times, 10.75)[3:], (0.0, 0.0, 0.0, 1.0))
        shares = [(20.0, 1.0), (50.0, 0.4), (51.0, 1.0)]
        self.assertEqual(replay.share_at(shares, 10.0), 1.0)
        self.assertEqual(replay.share_at(shares, 50.5), 0.4)
        self.assertEqual(replay.share_at(shares, 60.0), 1.0)


class RecordingToolsContractTest(unittest.TestCase):
    def test_every_recording_tool_is_tracked_and_documented(self) -> None:
        readme = (REPOSITORY / "tools/README.md").read_text()
        for tool in ("record_flight.sh", "record_batch.sh", "record_index.py",
                     "record_until_pass.sh", "video_check.py", "window_rig.sh",
                     "render_flight.sh"):
            self.assertTrue((REPOSITORY / "tools" / tool).is_file(), tool)
            self.assertIn(f"`{tool}`", readme)

    def test_the_video_check_judges_by_the_recorder_s_floors(self) -> None:
        check = (REPOSITORY / "tools/video_check.py").read_text()
        for name in ("MINIMUM_DISTINCT_FRAMES_PER_SECOND", "MINIMUM_DURATION_S"):
            self.assertIn(f"recorder.{name}", check)


if __name__ == "__main__":
    unittest.main()
