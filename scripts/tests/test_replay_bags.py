#!/usr/bin/env python3
"""The replay gate's records as a release of their own (roadmap item 46): the tool's round trip, the manifest."""

from __future__ import annotations

import contextlib
import importlib.util
import io
import json
import re
import tempfile
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
TOOL = REPOSITORY / "tools" / "replay_bags.py"
MANIFEST = REPOSITORY / "tools" / "replay_bags_manifest.json"
# A release's file is 2 GB at the most.
RELEASE_FILE_LIMIT_BYTES = 2_000_000_000


def load_tool():
    spec = importlib.util.spec_from_file_location("replay_bags", TOOL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ReplayBagsTest(unittest.TestCase):
    def test_a_record_cut_into_parts_comes_back_byte_for_byte(self) -> None:
        tool = load_tool()
        tool.PART_BYTES = 1000
        # The tool prints its progress; the test keeps it out of the suite's output.
        with tempfile.TemporaryDirectory() as directory, contextlib.redirect_stdout(io.StringIO()):
            root = Path(directory)
            record = root / "records" / "r1"
            (record / "stack_bag").mkdir(parents=True)
            contents = {
                "ros_launch_args.txt": b"enable_rviz:=false\n",
                "stack_bag/metadata.yaml": b"rosbag2_bagfile_information:\n",
                "stack_bag/stack_bag_0.mcap": bytes(range(256)) * 20,
            }
            for name, data in contents.items():
                (record / name).write_bytes(data)
            tool.pack([record], root / "out", "replay-bags-test")
            manifest = json.loads((root / "out" / MANIFEST.name).read_text())
            parts = manifest["records"][0]["parts"]
            self.assertGreater(len(parts), 5)
            self.assertTrue(all(part["size_bytes"] <= 1000 for part in parts))
            # The parts are taken from the cache: nothing is downloaded.
            self.assertTrue(tool.fetch(manifest, root / "back", root / "out"))
            for name, data in contents.items():
                self.assertEqual(data, (root / "back" / "r1" / name).read_bytes())
            # A file that differs fails the check; a part that differs is refused before it is unpacked.
            (root / "back" / "r1" / "ros_launch_args.txt").write_bytes(b"enable_rviz:=true\n")
            self.assertFalse(tool.verify_record(manifest["records"][0], root / "back"))
            spoiled = root / "out" / parts[1]["name"]
            spoiled.write_bytes(bytes(len(spoiled.read_bytes())))
            with self.assertRaises(SystemExit):
                tool.fetch(manifest, root / "again", root / "out")

    def test_the_manifest_names_parts_a_release_can_hold(self) -> None:
        tool = load_tool()
        manifest = json.loads(MANIFEST.read_text())
        self.assertEqual(tool.SCHEMA, manifest["schema"])
        self.assertRegex(manifest["tag"], r"^replay-bags-v\d+$")
        self.assertEqual(f"{tool.BASE_URL}/{manifest['tag']}", manifest["base_url"])
        self.assertTrue(manifest["records"])
        for record in manifest["records"]:
            with self.subTest(run=record["run"]):
                paths = {entry["path"] for entry in record["files"]}
                self.assertLessEqual({"ros_launch_args.txt", "stack_bag/metadata.yaml"}, paths)
                for part in record["parts"]:
                    self.assertTrue(part["name"].startswith(f"{manifest['tag']}-{record['run']}.tar.part"))
                    self.assertLessEqual(part["size_bytes"], RELEASE_FILE_LIMIT_BYTES)
                for entry in record["parts"] + record["files"]:
                    self.assertRegex(entry["sha256"], r"^[0-9a-f]{64}$")
                # The parts hold the files and the tar's headers, and no more than a block or two a file over.
                self.assertGreater(sum(part["size_bytes"] for part in record["parts"]),
                                   sum(entry["size_bytes"] for entry in record["files"]))

    def test_ci_starts_no_run_on_a_storage_tag(self) -> None:
        workflow = (REPOSITORY / ".github" / "workflows" / "ci.yml").read_text(encoding="utf-8")
        self.assertIsNotNone(re.search(r'tags-ignore: \["replay-bags-\*", "environment-assets-\*"\]', workflow))
        self.assertIn('branches: ["**"]', workflow)


if __name__ == "__main__":
    unittest.main()
