from __future__ import annotations

import os
import subprocess
import tempfile
import time
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "prune_sim_logs.sh"


def age(path: Path, days: float) -> None:
    stamp = time.time() - days * 86400.0
    os.utime(path, (stamp, stamp))


def write(path: Path, days_old: float) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("x", encoding="utf-8")
    age(path, days_old)


class PruneSimLogsTest(unittest.TestCase):
    def layout(self, root: Path) -> None:
        # Old, prunable entries.
        write(root / "log/runs/r001/ros.log", 10)
        write(root / "log/experiment_old/notes.txt", 30)
        write(root / "external/PX4-Autopilot/build/px4_sitl_default/rootfs/0/log/old.ulg", 12)
        # Recent entries and entries that are never pruned.
        write(root / "log/runs/r002/ros.log", 1)
        write(root / "log/runs/r003/ros.log", 20)
        write(root / "log/runs/r003/.keep", 20)
        write(root / "log/runs/r004/old.log", 20)
        write(root / "log/runs/r004/fresh.log", 0.1)
        # The tools' output is pruned as any log; a kept directory is not.
        write(root / "log/tools/run_r001.log", 40)
        write(root / "log/tools/journal/goal.md", 40)
        write(root / "log/tools/journal/.keep", 40)
        write(root / "external/PX4-Autopilot/build/px4_sitl_default/rootfs/0/log/new.ulg", 0.5)
        # Directories carry their own old mtimes.
        for directory in (
            "log/runs/r001", "log/experiment_old", "log/runs/r003", "log/runs/r004",
            "log/tools", "log/tools/journal", "log/runs", "log",
        ):
            age(root / directory, 30)
        # A symbolic link out of the repository is left alone.
        outside = root.parent / "outside"
        outside.mkdir(exist_ok=True)
        write(outside / "secret.log", 30)
        (root / "log/outside_link").symlink_to(outside)

    def run_script(self, root: Path, *arguments: str) -> str:
        completed = subprocess.run(
            [str(SCRIPT), "--root", str(root), *arguments],
            check=True,
            capture_output=True,
            text=True,
        )
        return completed.stdout

    def test_prunes_only_old_entries_of_the_known_directories(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "repo"
            root.mkdir()
            self.layout(root)

            preview = self.run_script(root, "--dry-run")
            self.assertIn("would delete 4 entries", preview)
            self.assertTrue((root / "log/runs/r001").exists())

            result = self.run_script(root)
            self.assertIn("deleted 4 entries older than 7 days", result)
            self.assertFalse((root / "log/runs/r001").exists())
            self.assertFalse((root / "log/experiment_old").exists())
            px4_log = root / "external/PX4-Autopilot/build/px4_sitl_default/rootfs/0/log"
            self.assertFalse((px4_log / "old.ulg").exists())
            self.assertTrue((px4_log / "new.ulg").exists())
            self.assertTrue((root / "log/runs/r002/ros.log").exists())
            self.assertTrue((root / "log/runs/r003/ros.log").exists())
            self.assertTrue((root / "log/runs/r004/old.log").exists())
            self.assertFalse((root / "log/tools/run_r001.log").exists())
            self.assertTrue((root / "log/tools/journal/goal.md").exists())
            self.assertTrue((root / "log/tools").is_dir())
            self.assertTrue((root / "log/outside_link").is_symlink())
            self.assertTrue((root.parent / "outside/secret.log").exists())

    def test_window_and_switch(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "repo"
            root.mkdir()
            self.layout(root)

            disabled = subprocess.run(
                [str(SCRIPT), "--root", str(root)],
                check=True,
                capture_output=True,
                text=True,
                env={**os.environ, "DRONE_GAZEBO_PRUNE_LOGS": "false"},
            ).stdout
            self.assertIn("disabled", disabled)
            self.assertTrue((root / "log/runs/r001").exists())

            wide = self.run_script(root, "--dry-run", "--older-than-days", "60")
            self.assertIn("would delete 0 entries", wide)
            with self.assertRaises(subprocess.CalledProcessError):
                self.run_script(root, "--older-than-days", "0")

    def test_the_heavy_data_directory_is_pruned_by_the_same_rule(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "repo"
            root.mkdir()
            self.layout(root)
            heavy = Path(directory) / "heavy"
            # A bag nobody kept, a kept bag beside it, a kept directory, a fresh bag, a loose old file.
            write(heavy / "goal/bags/r010/stack_bag.mcap", 20)
            write(heavy / "goal/bags/r011/stack_bag.mcap", 20)
            write(heavy / "goal/bags/r011/.keep", 20)
            write(heavy / "datasets/euroc/data.zip", 90)
            write(heavy / "datasets/.keep", 90)
            write(heavy / "goal/bags/r012/stack_bag.mcap", 1)
            write(heavy / "goal/notes.txt", 20)
            write(heavy / "unkept/old/bag.mcap", 20)
            for old in ("goal/bags/r010", "goal/bags/r011", "goal/bags", "goal", "datasets/euroc", "datasets",
                        "unkept/old", "unkept"):
                age(heavy / old, 30)
            environment = {**os.environ, "DRONE_GAZEBO_HEAVY_DATA_DIR": str(heavy)}

            def run(*arguments: str) -> str:
                return subprocess.run([str(SCRIPT), "--root", str(root), *arguments], check=True,
                                      capture_output=True, text=True, env=environment).stdout

            self.assertIn("would delete 3 entries", run("--dry-run", "--heavy-only"))
            self.assertTrue((heavy / "goal/bags/r010").exists())

            # The timer's call leaves the logs alone; the wrappers' call prunes both.
            self.assertIn("deleted 3 entries", run("--heavy-only"))
            self.assertTrue((root / "log/runs/r001").exists())
            self.assertFalse((heavy / "goal/bags/r010").exists())
            self.assertFalse((heavy / "goal/notes.txt").exists())
            self.assertFalse((heavy / "unkept").exists())
            self.assertTrue((heavy / "goal/bags/r011/stack_bag.mcap").exists())
            self.assertTrue((heavy / "goal/bags/r012/stack_bag.mcap").exists())
            self.assertTrue((heavy / "datasets/euroc/data.zip").exists())
            self.assertIn("deleted 4 entries", run())
            self.assertFalse((root / "log/runs/r001").exists())

            # Unset, nothing outside the repository is read; a directory that holds the repository is refused.
            write(heavy / "later/bag.mcap", 20)
            age(heavy / "later", 30)
            self.run_script(root, "--older-than-days", "1")
            self.assertTrue((heavy / "later/bag.mcap").exists())
            refused = subprocess.run([str(SCRIPT), "--root", str(root), "--dry-run"], capture_output=True, text=True,
                                     env={**os.environ, "DRONE_GAZEBO_HEAVY_DATA_DIR": directory})
            self.assertEqual(refused.returncode, 2)
            self.assertTrue((root / "log").is_dir())


if __name__ == "__main__":
    unittest.main()
