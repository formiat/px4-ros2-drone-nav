#!/usr/bin/env python3
"""tools/series_means.py counts every counted flight of a series table, whatever was voided before it."""

from __future__ import annotations

import importlib.util
import unittest
from pathlib import Path

TOOL = Path(__file__).resolve().parents[2] / "tools" / "series_means.py"
SPEC = importlib.util.spec_from_file_location("series_means", TOOL)
assert SPEC is not None and SPEC.loader is not None
series_means = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(series_means)


class CountedFlightTest(unittest.TestCase):
    def counted(self, line: str) -> tuple[str, str] | None:
        match = series_means.COUNTED.match(line)
        return (match.group(1), match.group(2)) if match else None

    def test_a_slot_counted_at_its_first_attempt(self) -> None:
        self.assertEqual(self.counted("urban-lidar 1 r5047: r5047 VALID; done 6 of 10 at 13:06:24"),
                         ("urban-lidar", "r5047"))

    def test_a_slot_counted_after_voided_attempts(self) -> None:
        # r5041 of the acceptance of 2026-12-09: three attempts stopped by the watchdog before it, and the series'
        # mean was printed over three camera flights of five.
        line = ("urban-cameras 1 r5041: r5038 WATCHDOG median 0.37 over the last 30 s against 0.56;"
                "r5039 WATCHDOG median 0.52 over the last 30 s against 0.56;"
                "r5040 WATCHDOG median 0.39 over the last 30 s against 0.56;r5041 VALID; done 1 of 10 at 12:17:05")
        self.assertEqual(self.counted(line), ("urban-cameras", "r5041"))

    def test_a_round_that_counted_nothing_is_no_flight(self) -> None:
        self.assertIsNone(self.counted("urban-cameras 2 not counted, round 1: r5042 WATCHDOG median 0.48 over the "
                                       "last 30 s against 0.56; at 12:20:00"))
        self.assertIsNone(self.counted("SERIES start 2026-12-09 11:38:38 -0300 commit 6201a87a groups "
                                       "urban-cameras:5 urban-lidar:5 extra none total 10"))


if __name__ == "__main__":
    unittest.main()
