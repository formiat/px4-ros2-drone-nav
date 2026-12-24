"""The inspection's faces in the mission's own node (roadmap item 47; the owner's rules of 2026-12-18): the
survey node in its inspection mode, started alone, with the stack round it played by
scripts/tests/inspection_stack_double.py. The object is a wall whose two faces the memory has seen. Without a
face named the hall's side is framed and the far side, whose way is 40 m by the planner's route against the
object's bound of 31 m, is closed at its first viewpoint; with the hall's face named no goal is sent to the far
side at all. No flight of the acceptance executes the first: a wall is flown with its face named. And the
frame's distance by the scan itself (specification K132): a vehicle that rests 0.6 m short of its viewpoints is
sent to each again and frames it at the distance."""
import os
import re
import signal
import subprocess
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
NODE = REPOSITORY / "install/drone_city_nav/lib/drone_city_nav/survey_mission_node"
DOUBLE = Path(__file__).with_name("inspection_stack_double.py")
WALL_FAR_X_M = 10.5


def inspection(domain: int, face: str) -> tuple[subprocess.Popen, subprocess.Popen]:
    environment = {**os.environ, "ROS_DOMAIN_ID": str(domain)}
    setup = f"source '{REPOSITORY}/install/setup.bash' && exec "
    node = subprocess.Popen(
        ["bash", "-c", f"{setup}'{NODE}' --ros-args -p inspection_mission:=true -p px4_local_origin_x_m:=0.0 "
                       "-p px4_local_origin_y_m:=0.0 -p reading_period_s:=0.5"],
        env=environment, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN))
    double = subprocess.Popen(["bash", "-c", f"{setup}python3 '{DOUBLE}' {face}"], env=environment,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return node, double


class InspectionFacesProcessTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        # Both inspections at once, each in a ROS domain of its own.
        runs = {"every": inspection(95, ""), "named": inspection(96, "-1 0 0"),
                "short": inspection(97, "-1 0 0 short")}
        cls.said = {}
        for name, (node, double) in runs.items():
            try:
                commands, _ = double.communicate(timeout=90.0)
            finally:
                node.terminate()
                try:
                    log, _ = node.communicate(timeout=10.0)
                except subprocess.TimeoutExpired:
                    node.kill()
                    log, _ = node.communicate()
            cls.said[name] = (commands, log)

    def goals(self, name: str) -> list[tuple[float, float, float]]:
        return [tuple(float(value) for value in found.groups())
                for found in re.finditer(r"COMMAND goal ([-\d.]+) ([-\d.]+) ([-\d.]+)", self.said[name][0])]

    def test_a_wall_without_a_face_is_framed_on_the_near_side_and_its_far_face_is_closed_for_its_way(self) -> None:
        commands, log = self.said["every"]
        self.assertIn("END home=True", commands, log[-3000:])
        self.assertIn("face=every", log)
        self.assertIn("way_bound_m=31.00", log)
        frames = log.count("INSPECTION_FRAME index=")
        self.assertGreaterEqual(frames, 2)
        skipped = re.findall(r"INSPECTION_VIEWPOINT_SKIPPED index=\d+ stage=approach reason=way way_m=([\d.]+) "
                             r"flown_m=([\d.]+) route_m=([\d.]+) bound_m=([\d.]+) closed_face=\(([-\d.]+),", log)
        # One viewpoint of the far face is given up, with the reason and the lengths, and the face with it.
        self.assertEqual(1, len(skipped), log[-3000:])
        way_m, flown_m, route_m, bound_m, normal_x = (float(value) for value in skipped[0])
        self.assertEqual(40.0, route_m)
        self.assertAlmostEqual(way_m, flown_m + route_m, places=1)
        self.assertGreater(way_m, bound_m)
        self.assertGreater(normal_x, 0.7)
        self.assertNotIn("reason=time", log)
        # One goal went to the far side, the one whose route was read; every frame was taken on the near side.
        self.assertEqual(1, sum(1 for goal in self.goals("every") if goal[0] > WALL_FAR_X_M))
        self.assertRegex(log, r"INSPECTION_PLAN .* viewpoints=0 other_face_points=0 closed_faces=1")
        self.assertIn(f"INSPECTION_DONE viewpoints={frames + 1} frames={frames} skipped=1", log)

    def test_a_wall_with_its_face_named_is_never_flown_to_on_its_far_side(self) -> None:
        commands, log = self.said["named"]
        self.assertIn("END home=True", commands, log[-3000:])
        self.assertIn("face=named normal=(-1.000,0.000,0.000)", log)
        self.assertGreaterEqual(log.count("INSPECTION_FRAME index="), 2)
        self.assertTrue(self.goals("named"))
        self.assertFalse([goal for goal in self.goals("named") if goal[0] > WALL_FAR_X_M])
        self.assertNotIn("INSPECTION_VIEWPOINT_SKIPPED", log)
        self.assertRegex(log, r"INSPECTION_PLAN .* other_face_points=384 closed_faces=0")

    def test_a_vehicle_that_rests_short_of_a_viewpoint_is_sent_to_it_again_by_the_scans_range(self) -> None:
        commands, log = self.said["short"]
        self.assertIn("END home=True", commands, log[-3000:])
        again = re.findall(r"INSPECTION_VIEWPOINT_AGAIN index=(\d+) again=(\d+) range_m=([\d.]+)", log)
        frames = [float(value) for value in re.findall(r"INSPECTION_FRAME index=\d+ .* range_m=([\d.]+)", log)]
        self.assertGreaterEqual(len(frames), 2, log[-3000:])
        # Every viewpoint was flown again once, and framed at the distance. Where the scans have laid a plane on
        # the wall the viewpoint stands the distance from the face they return from, and the vehicle 0.6 m short
        # of it reads 2.1 m; a cell no plane reaches is held at its centre, an eighth of a metre behind that face
        # (K110), its viewpoint stands 1.375 m from the face and the vehicle short of it reads 1.975 m. Both are
        # past the 0.35 m at which a range too far asks for the viewpoint again (K132).
        self.assertEqual(len(frames), len(again), log[-3000:])
        for index, time, range_m in again:
            self.assertEqual("1", time)
            self.assertLessEqual(min(abs(float(range_m) - 2.1), abs(float(range_m) - 1.975)), 0.05, range_m)
        for range_m in frames:
            self.assertAlmostEqual(1.5, range_m, delta=0.05)
        # Without a scan nothing is flown again.
        self.assertNotIn("INSPECTION_VIEWPOINT_AGAIN", self.said["named"][1])


if __name__ == "__main__":
    unittest.main()
