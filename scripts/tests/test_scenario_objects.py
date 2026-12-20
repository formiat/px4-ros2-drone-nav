"""Roadmap item 47: the objects a scenario sets down in the running world (scripts/scenario_objects.py)."""

import sys
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPOSITORY / "scripts"))

import scenario_objects as objects  # noqa: E402


class ScenarioObjectsTest(unittest.TestCase):
    def test_an_object_is_a_box_by_its_corners(self) -> None:
        boxes = objects.parse_boxes("6.5,26,7.75,9.5,30,10.75; -1,-2,0,1,2,3")
        self.assertEqual(2, len(boxes))
        self.assertEqual((8.0, 28.0, 9.25), boxes[0].centre)
        self.assertEqual((3.0, 4.0, 3.0), boxes[0].size)
        self.assertEqual((0.0, 0.0, 1.5), boxes[1].centre)
        self.assertEqual([], objects.parse_boxes(" ; "))
        with self.assertRaises(ValueError):
            objects.parse_boxes("0,0,0,1,1")
        with self.assertRaises(ValueError):
            objects.parse_boxes("0,0,0,1,1,0")

    def test_the_object_is_a_static_textured_box_with_a_collision(self) -> None:
        sdf = objects.object_sdf(1, objects.parse_boxes("6.5,26,7.75,9.5,30,10.75")[0], Path("/tmp/texture.png"))
        self.assertIn('<model name="scenario_object_1"><static>true</static>', sdf)
        self.assertIn("<pose>8.0 28.0 9.25 0 0 0</pose>", sdf)
        self.assertEqual(2, sdf.count("<box><size>3.0 4.0 3.0</size></box>"))
        self.assertIn('<collision name="body">', sdf)
        self.assertIn("<albedo_map>/tmp/texture.png</albedo_map>", sdf)

    def test_the_objects_stay_in_the_evaluation_component(self) -> None:
        # The runtime starts the script on SCENARIO_OBJECTS, the variable reaches the container and the manifest,
        # and no production source or launch file names it or the objects: the mission's object is its command's.
        runtime = (REPOSITORY / "scripts" / "runtime_evidence_runtime.sh").read_text()
        self.assertIn('if [[ -n "${SCENARIO_OBJECTS:-}" ]]; then', runtime)
        # With the equals sign: a box that begins at a negative x is no option.
        self.assertIn('--objects="${SCENARIO_OBJECTS}"', runtime)
        self.assertIn("    MOVING_BODIES MOVING_BODY_SEED SCENARIO_OBJECTS \\\n    HEAT_SOURCES", runtime)
        container = (REPOSITORY / "scripts" / "container_run.sh").read_text()
        self.assertIn("  MOVING_BODY_SEED\n  SCENARIO_OBJECTS\n", container)
        production = [*(REPOSITORY / "drone_city_nav" / "src").rglob("*.[ch]pp"),
                      *(REPOSITORY / "drone_city_nav" / "include").rglob("*.hpp"),
                      *(REPOSITORY / "drone_city_nav" / "launch").glob("*.py"),
                      *(REPOSITORY / "rust").rglob("*.rs")]
        self.assertGreater(len(production), 100)
        for source in production:
            text = source.read_text()
            self.assertNotIn("SCENARIO_OBJECTS", text, source.name)
            self.assertNotIn("scenario_object", text, source.name)

    def test_the_place_and_the_truth_tools_are_recorded(self) -> None:
        readme = (REPOSITORY / "tools/README.md").read_text(encoding="utf-8")
        for tool in ("object_candidates.py", "truth_with_box.py", "inspection_routes.py"):
            self.assertTrue((REPOSITORY / "tools" / tool).is_file(), tool)
            self.assertIn(f"| `{tool}` |", readme)


if __name__ == "__main__":
    unittest.main()
