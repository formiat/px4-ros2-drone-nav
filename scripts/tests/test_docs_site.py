#!/usr/bin/env python3
"""The documentation site (roadmap item 62): its source holds every page of docs/ with no link that leads out of the
site, the README as its front page and an llms.txt that names every page; the workflow that publishes it is pinned
and writes nothing but the Pages deployment."""

from __future__ import annotations

import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

REPOSITORY = Path(__file__).resolve().parents[2]
WORKFLOW = REPOSITORY / ".github" / "workflows" / "pages.yml"
SITE = "https://example.github.io/stack"


class DocsSiteTest(unittest.TestCase):
    def test_the_source_holds_every_page_and_no_link_leaves_the_site(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "site"
            subprocess.run([sys.executable, str(REPOSITORY / "tools/docs_site.py"), str(out),
                            "--repository", "example/stack", "--site", SITE], check=True, capture_output=True)
            pages = sorted(path.relative_to(REPOSITORY / "docs")
                           for path in (REPOSITORY / "docs").rglob("*.md"))
            self.assertTrue(pages)
            llms = (out / "llms.txt").read_text(encoding="utf-8")
            self.assertTrue(llms.startswith("# "))
            self.assertIn("\n> ", llms)
            for page in pages:
                with self.subTest(page=str(page)):
                    self.assertTrue((out / page).is_file())
                    self.assertIn(f"]({SITE}/{page.with_suffix('.html').as_posix()})", llms)
            for built in [*(out / page for page in pages), out / "index.md"]:
                for target in re.findall(r"\]\(([^)\s]+)\)", built.read_text(encoding="utf-8")):
                    if target.startswith(("http://", "https://", "mailto:", "#")):
                        continue
                    with self.subTest(page=str(built.relative_to(out)), link=target):
                        resolved = (built.parent / target.split("#")[0]).resolve()
                        self.assertTrue(resolved.is_relative_to(out.resolve()), "the link leaves the site")
                        self.assertTrue(resolved.exists(), "the link leads to no page")
            # "Improve this page" leads to the file a page was rendered from: the README for the front page, a
            # page of docs/ with its directory (the theme's own link named the page's place in the site's source:
            # 404 on every page).
            for built in [*(out / page for page in pages), out / "index.md"]:
                with self.subTest(page=str(built.relative_to(out))):
                    front = re.match(r"---\nsource_path: (\S+)\n---\n", built.read_text(encoding="utf-8"))
                    self.assertIsNotNone(front)
                    self.assertTrue((REPOSITORY / front.group(1)).is_file())
            self.assertTrue((out / "index.md").read_text(encoding="utf-8").startswith(
                "---\nsource_path: README.md\n---\n"))
            self.assertTrue((out / "specification.md").read_text(encoding="utf-8").startswith(
                "---\nsource_path: docs/specification.md\n---\n"))
            layout = (out / "_layouts/default.html").read_text(encoding="utf-8")
            self.assertIn('href="https://github.com/example/stack/edit/main/{{ page.source_path }}"', layout)
            self.assertNotIn("github_edit_link", layout)
            index = (out / "index.md").read_text(encoding="utf-8")
            # The clip at the README's head is on the site too: what is not a page is copied where it stands.
            self.assertIn("](media/flight_hall.gif)", index)
            self.assertTrue((out / "media/flight_hall.gif").is_file())
            self.assertIn("](https://github.com/example/stack/blob/main/CHANGELOG.md)", index)
            config = yaml.safe_load((out / "_config.yml").read_text(encoding="utf-8"))
            self.assertEqual("https://example.github.io", config["url"])
            self.assertEqual("/stack", config["baseurl"])
            self.assertIn("jekyll-sitemap", config["plugins"])

    def test_the_workflow_is_pinned_and_only_the_deployment_writes(self) -> None:
        text = WORKFLOW.read_text(encoding="utf-8")
        workflow = yaml.safe_load(text)
        uses = re.findall(r"^\s*-?\s*uses:\s*(\S+)", text, flags=re.MULTILINE)
        self.assertTrue(uses)
        for action in uses:
            with self.subTest(action=action):
                self.assertRegex(action, r"^[\w.-]+/[\w.-]+@[0-9a-f]{40}$")
        self.assertEqual({"contents": "read"}, workflow["permissions"])
        self.assertNotIn("secrets.", text)
        self.assertNotIn("permissions", workflow["jobs"]["build"])
        self.assertEqual({"pages": "write", "id-token": "write"}, workflow["jobs"]["deploy"]["permissions"])
        # The site's address reaches the script through the environment, never pasted into the command.
        self.assertNotIn("${{", next(step["run"] for step in workflow["jobs"]["build"]["steps"] if "run" in step))


if __name__ == "__main__":
    unittest.main()
