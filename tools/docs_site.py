#!/usr/bin/env python3
"""The documentation site's source, built from the repository's own pages (roadmap item 62, step 3):

    python3 tools/docs_site.py OUT --repository OWNER/NAME --site https://OWNER.github.io/NAME

OUT receives what GitHub Pages' Jekyll builds: every Markdown page of docs/ where it stands, the README as
index.md, a _config.yml (the theme, the sitemap plugin, the site's address) and llms.txt, the index for assistants
that read a site (llmstxt.org: a title, a summary, a link a page with its first sentence). A link that stays
inside docs/ is left as it is, and the site's builder turns it into the page's address; a link that leaves docs/
(a script, a tool, the changelog) would lead nowhere on the site and becomes that file's address in the
repository. The pages are not edited in the tree: the site is their rendering, nothing else is its source.
The repository and the site's address are arguments, so a fork builds its own site with the same command."""
from __future__ import annotations

import argparse
import os
import re
import shutil
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
DOCS = REPO / "docs"
LINK = re.compile(r"\]\(([^)\s]+)\)")
EXTERNAL = ("http://", "https://", "mailto:", "#")


def rewritten(text: str, page: Path, repository: str) -> str:
    """The page's text with the links that leave docs/ pointing at the repository on GitHub. `page` is the file the
    text was read from, the README included: its links into docs/ become the site's own."""

    def replace(match: re.Match[str]) -> str:
        target = match.group(1)
        if target.startswith(EXTERNAL):
            return match.group(0)
        path, _, anchor = target.partition("#")
        resolved = (page.parent / path).resolve()
        suffix = f"#{anchor}" if anchor else ""
        if resolved.is_relative_to(DOCS):
            # Where the page stands on the site: the README at its root, a page of docs/ at its own place.
            stands = DOCS if page.parent == REPO else page.parent
            return f"]({Path(os.path.relpath(resolved, stands)).as_posix()}{suffix})"
        if not resolved.is_relative_to(REPO):
            return match.group(0)
        kind = "tree" if resolved.is_dir() else "blob"
        return f"](https://github.com/{repository}/{kind}/main/{resolved.relative_to(REPO).as_posix()}{suffix})"

    return LINK.sub(replace, text)


def title_and_sentence(text: str) -> tuple[str, str]:
    """A page's first heading and the first sentence of its first paragraph, on one line."""
    title = next((line[2:].strip() for line in text.splitlines() if line.startswith("# ")), "")
    paragraph: list[str] = []
    for line in text.splitlines():
        if line.startswith(("#", "|", "```", "[!", "- ", "* ", ">")) or not line.strip():
            if paragraph:
                break
            continue
        paragraph.append(line.strip())
    plain = re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", " ".join(paragraph)).replace("`", "").replace("**", "")
    sentence = re.split(r"(?<=[.:;])\s", plain, maxsplit=1)[0].rstrip(":;")
    return title, sentence


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("out", type=Path)
    parser.add_argument("--repository", required=True, help="OWNER/NAME on GitHub")
    parser.add_argument("--site", required=True, help="the site's address, without a trailing slash")
    arguments = parser.parse_args()
    out: Path = arguments.out
    site = arguments.site.rstrip("/")
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)

    pages = sorted(DOCS.rglob("*.md"))
    entries: list[tuple[str, str, str]] = []
    for page in pages:
        text = page.read_text(encoding="utf-8")
        target = out / page.relative_to(DOCS)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(rewritten(text, page, arguments.repository), encoding="utf-8")
        title, sentence = title_and_sentence(text)
        entries.append((page.relative_to(DOCS).with_suffix(".html").as_posix(), title, sentence))

    readme = (REPO / "README.md").read_text(encoding="utf-8")
    (out / "index.md").write_text(rewritten(readme, REPO / "README.md", arguments.repository), encoding="utf-8")
    name, _ = title_and_sentence(readme)
    description = next(paragraph for paragraph in readme.split("\n\n") if paragraph.startswith("An autonomous UAV"))
    description = " ".join(description.split())

    (out / "_config.yml").write_text(
        f"title: {name}\n"
        f"description: >-\n  {description.split('. ')[0]}.\n"
        f"url: {site.rsplit('/', 1)[0] if site.count('/') > 2 else site}\n"
        f"baseurl: {'/' + site.rsplit('/', 1)[1] if site.count('/') > 2 else ''}\n"
        "theme: jekyll-theme-primer\n"
        "plugins:\n  - jekyll-sitemap\n  - jekyll-relative-links\n  - jekyll-optional-front-matter\n"
        "  - jekyll-titles-from-headings\n"
        "relative_links:\n  enabled: true\n  collections: false\n"
        "titles_from_headings:\n  strip_title: false\n",
        encoding="utf-8",
    )

    guide = [entry for entry in entries if entry[0].startswith("guide/")]
    reference = [entry for entry in entries if not entry[0].startswith("guide/")]
    lines = [f"# {name}", "", f"> {description}", "",
             "Simulation only (PX4 SITL in Gazebo Harmonic): no real aircraft has flown this stack. Every figure in "
             "these pages is measured in the simulator and judged by the simulator's truth.", "",
             f"The pages are rendered from the Markdown of https://github.com/{arguments.repository} (the `docs/` "
             "directory and the README); the source of a page is the same path there with `.md`.", ""]
    for heading, group in (("Guide", guide), ("Reference", reference)):
        lines += [f"## {heading}", ""]
        lines += [f"- [{title}]({site}/{path}): {sentence}" for path, title, sentence in group]
        lines.append("")
    (out / "llms.txt").write_text("\n".join(lines), encoding="utf-8")
    print(f"docs_site: {len(pages)} pages, index.md, llms.txt and _config.yml in {out}")


if __name__ == "__main__":
    main()
