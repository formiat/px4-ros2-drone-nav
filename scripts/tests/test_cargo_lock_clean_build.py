#!/usr/bin/env python3
"""The first build of a clean clone leaves the checkout clean: no lock file names a patch of the workspace's own
messages. colcon-ros-cargo patches in every crate an install prefix registers under `rust_packages`, and cargo writes
the patches a package does not use into its lock file; the image's message generator registers none for the
workspace's package. A lock file written in a workspace that still held the marker of the generator before it
(flight_supervisor's, from 785a926b) was rewritten by the first build of every clean clone, and the mission check
refuses a flight from a checkout that is not committed (seen in the second checkout of roadmap item 36's measurement,
2026-12-09)."""

from __future__ import annotations

import re
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]


class CargoLockCleanBuildTest(unittest.TestCase):
    def test_no_lock_file_names_a_patch_of_the_workspaces_own_messages(self) -> None:
        locks = sorted(REPOSITORY.glob("*/Cargo.lock"))
        self.assertTrue(locks)
        for lock in locks:
            unused = re.findall(r'\[\[patch\.unused\]\]\nname = "([^"]+)"', lock.read_text())
            self.assertNotIn("drone_city_nav", unused, lock)


if __name__ == "__main__":
    unittest.main()
