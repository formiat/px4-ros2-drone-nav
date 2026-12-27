#!/usr/bin/env python3
"""tools/tree_hash.sh names the working tree a gate judged: HEAD's tree when nothing differs, another once a tracked
file changes or an untracked one appears, and the checkout's own index is left as it was."""

from __future__ import annotations

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

TOOL = Path(__file__).resolve().parents[2] / "tools" / "tree_hash.sh"


def run(directory: Path, *command: str) -> str:
    return subprocess.run(command, cwd=directory, check=True, capture_output=True, text=True).stdout.strip()


class TreeHashTest(unittest.TestCase):
    def test_the_hash_follows_the_working_tree_and_not_the_index(self) -> None:
        with tempfile.TemporaryDirectory() as root:
            repository = Path(root)
            (repository / "tools").mkdir()
            shutil.copy(TOOL, repository / "tools" / "tree_hash.sh")
            (repository / "source.txt").write_text("one\n", encoding="utf-8")
            (repository / ".gitignore").write_text("log/\n", encoding="utf-8")
            run(repository, "git", "init", "-q")
            run(repository, "git", "add", "--all")
            run(repository, "git", "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "base")
            head = run(repository, "git", "rev-parse", "HEAD^{tree}")
            self.assertEqual(head, run(repository, "tools/tree_hash.sh"))
            # An ignored file is nothing a gate judges.
            (repository / "log").mkdir()
            (repository / "log" / "gate_all.log").write_text("x\n", encoding="utf-8")
            self.assertEqual(head, run(repository, "tools/tree_hash.sh"))
            (repository / "source.txt").write_text("two\n", encoding="utf-8")
            changed = run(repository, "tools/tree_hash.sh")
            self.assertNotEqual(head, changed)
            (repository / "new.txt").write_text("new\n", encoding="utf-8")
            self.assertNotEqual(changed, run(repository, "tools/tree_hash.sh"))
            # The checkout's index was not touched: nothing is staged.
            self.assertEqual("", run(repository, "git", "diff", "--cached", "--name-only"))
            # After the commit of everything the hash is the commit's tree.
            run(repository, "git", "add", "--all")
            run(repository, "git", "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "next")
            self.assertEqual(run(repository, "git", "rev-parse", "HEAD^{tree}"), run(repository, "tools/tree_hash.sh"))


if __name__ == "__main__":
    unittest.main()
