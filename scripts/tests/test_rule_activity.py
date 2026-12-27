#!/usr/bin/env python3
"""tools/rule_activity.py reads every form of a signature of the rule index the way the index's legend says."""

from __future__ import annotations

import importlib.util
import json
import tempfile
import unittest
from pathlib import Path

TOOL = Path(__file__).resolve().parents[2] / "tools" / "rule_activity.py"
SPEC = importlib.util.spec_from_file_location("rule_activity", TOOL)
assert SPEC is not None and SPEC.loader is not None
rule_activity = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(rule_activity)

INDEX = """| Rule | Kind | Code | Test | Signature | Flights | Note |
|---|---|---|---|---|---|---|
| K1 | execution | `a.cpp` | `a_test.cpp` | `log GATE state=open* held`; `log GATE reason=late` | - | |
| K2 | execution | `a.cpp` | `a_test.cpp` | `field STATUS dropped > 0` | - | |
| K3 | execution | `a.cpp` | `a_test.cpp` | `value endpoint_exceeded` | - | |
| K4 | execution | `a.cpp` | `a_test.cpp` | `track limiter == clearance` | - | |
| K5 | execution | `a.cpp` | `a_test.cpp` | `track readings > 0` | - | |
| K6 | execution | `a.cpp` | `a_test.cpp` | `track share < 1` | - | |
| K7 | execution | `a.cpp` | `a_test.cpp` | `shared K2` | - | |
| K8 | document | `a.cpp` | `a_test.cpp` | - | - | |
"""

PREFIX = "[node-1] [INFO] [1.0] [node]: "


class RuleActivityTest(unittest.TestCase):
    def flight(self, log: list[str], ticks: list[dict]) -> dict:
        with tempfile.TemporaryDirectory() as root:
            index = Path(root) / "index.md"
            index.write_text(INDEX, encoding="utf-8")
            rules = rule_activity.read_index(index)
            run = Path(root) / "runs" / "r1"
            (run / "mppi").mkdir(parents=True)
            (run / "ros_drone_nav.log").write_text("".join(PREFIX + line + "\n" for line in log), encoding="utf-8")
            (run / "mppi" / "mppi_track.jsonl").write_text(
                "".join(json.dumps(tick, separators=(",", ":")) + "\n" for tick in ticks), encoding="utf-8")
            (run / "manifest.json").write_text(json.dumps({
                "effective_overrides": {"NAVIGATION_SENSOR_PROFILE": "lidar"},
                "mission": {"scenario": {"path": "config/urban_circuit_practice_01_point_to_point_scenario.json"}},
            }), encoding="utf-8")
            counted = {rule: {"items": entry["items"]} for rule, entry in rules.items() if entry["items"]}
            return rule_activity.read_flight(("r1", str(run), counted, True))

    def test_every_form_is_met_by_its_record(self) -> None:
        flight = self.flight(
            ["GATE state=open_wide held count=1", "STATUS dropped=3 kept=9", "ROUTE status=endpoint_exceeded"],
            [{"limiter": "clearance", "readings": 2, "share": 0.4}])
        self.assertEqual(flight["acted"], {"K1": 1, "K2": 1, "K3": 1, "K4": 1, "K5": 1, "K6": 1})
        self.assertEqual((flight["set"], flight["world"], flight["counted"]),
                         ("lidar", "urban_circuit_practice_01", True))

    def test_a_record_that_does_not_meet_the_signature_is_readable_and_not_acted(self) -> None:
        flight = self.flight(
            ["GATE state=shut held", "GATE state=open", "STATUS dropped=0 kept=9", "ROUTE status=endpoint"],
            [{"limiter": "clearance_route", "readings": 0, "share": 1}])
        self.assertEqual(flight["acted"], {})
        # The lines and the fields stood in the flight's records: the rule could have been seen there.
        self.assertEqual(flight["readable"], {"K1", "K2", "K4", "K5", "K6"})

    def test_a_flight_of_an_older_code_shows_neither(self) -> None:
        flight = self.flight(["STATUS kept=9"], [{"limiter": "cruise"}])
        self.assertEqual(flight["acted"], {})
        self.assertEqual(flight["readable"], {"K4"})

    def test_the_last_word_of_a_series_journal_decides_a_run(self) -> None:
        with tempfile.TemporaryDirectory() as root:
            (Path(root) / "world_series_abc.txt").write_text(
                "urban-cameras 1 r5041: r5038 WATCHDOG median 0.37;r5041 VALID; done 1 of 10 at 12:17:05\n"
                "urban-cameras 2 r5043: r5042 VOID host; r5043 VALID; done 2 of 10 at 12:30:00\n", encoding="utf-8")
            self.assertEqual(rule_activity.series_verdicts(Path(root)),
                             {"r5038": False, "r5041": True, "r5042": False, "r5043": True})


if __name__ == "__main__":
    unittest.main()
