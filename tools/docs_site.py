#!/usr/bin/env python3
"""The documentation site's source, built from the repository's own pages (roadmap item 62, step 3):

    python3 tools/docs_site.py OUT --repository OWNER/NAME --site https://OWNER.github.io/NAME

OUT receives what GitHub Pages' Jekyll builds: every Markdown page of docs/ where it stands with the pictures
beside them, the README as index.md, a _config.yml (the theme, the sitemap plugin, the site's address) and llms.txt, the index for assistants
that read a site (llmstxt.org: a title, a summary, a link a page with its first sentence). A page of docs/ carries
its own description, which a search engine shows under its title; the front page's title is the project's name
with a tagline. A link that stays
inside docs/ is left as it is, and the site's builder turns it into the page's address; a link that leaves docs/
(a script, a tool, the changelog) would lead nowhere on the site and becomes that file's address in the
repository. Every page carries the path of the file it was rendered from, and the layout's "Improve this page"
leads there: the theme's own link is built from the page's place in OUT, which is no file of the repository (the
front page is the README, a page of docs/ stands without its directory). The pages are not edited in the tree:
the site is their rendering, nothing else is its source.
The repository and the site's address are arguments, so a fork builds its own site with the same command."""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import textwrap
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
DOCS = REPO / "docs"
LINK = re.compile(r"\]\(([^)\s]+)\)")
# jekyll-theme-primer's default layout (0.6.0, MIT), its footer's link led to the page's source in the repository.
LAYOUT = """<!DOCTYPE html>
<html lang="{{ site.lang | default: "en-US" }}">
  <head>
    <meta charset="UTF-8">
    <meta http-equiv="X-UA-Compatible" content="IE=edge">
    <meta name="viewport" content="width=device-width, initial-scale=1">

{% seo %}
    <link rel="stylesheet" href="{{ "/assets/css/style.css?v=" | append: site.github.build_revision | relative_url }}">
    {% include head-custom.html %}
  </head>
  <body>
    <div class="container-lg px-3 my-5 markdown-body">
      {% if site.title and site.title != page.title %}
      <h1><a href="{{ "/" | absolute_url }}">{{ site.title }}</a></h1>
      {% endif %}

      {{ content }}

      {% if page.source_path %}
      <div class="footer border-top border-gray-light mt-5 pt-3 text-right text-gray">
        This site is rendered from the repository.
        <a href="https://github.com/REPOSITORY/edit/main/{{ page.source_path }}">Improve this page</a>.
      </div>
      {% endif %}
    </div>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/anchor-js/4.1.0/anchor.min.js" integrity="sha256-lZaRhKri35AyJSypXXs4o6OPFTbTmUoltBbDCbdzegg=" crossorigin="anonymous"></script>
    <script>anchors.add();</script>
  </body>
</html>
"""
EXTERNAL = ("http://", "https://", "mailto:", "#")
# The front page's title beside the project's name, in the words the project is searched by (roadmap item 62).
TAGLINE = "Open-source autonomous quadcopter navigation without GPS"
# A search engine's verification file is served and is no page of the site: it stays out of the sitemap.
VERIFICATION = "google*.html"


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


def with_source(text: str, source: Path, description: str = "") -> str:
    """The page with the path of the file it comes from, for the layout's link, and its description if it has one."""
    front = f"source_path: {source.relative_to(REPO).as_posix()}\n"
    if description:
        front += f"description: {json.dumps(description, ensure_ascii=False)}\n"
    return f"---\n{front}---\n{text}"


def first_paragraph(text: str) -> str:
    """A page's first paragraph of prose on one line, without its links' targets and its marks. What stands in a
    code fence is no prose."""
    paragraph: list[str] = []
    fenced = False
    for line in text.splitlines():
        if line.startswith("```"):
            fenced = not fenced
        if fenced or line.startswith(("#", "|", "```", "[!", "- ", "* ", ">")) or not line.strip():
            if paragraph:
                break
            continue
        paragraph.append(line.strip())
    return re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", " ".join(paragraph)).replace("`", "").replace("**", "")


def title_and_sentence(text: str) -> tuple[str, str]:
    """A page's first heading and the first sentence of its first paragraph, on one line."""
    title = next((line[2:].strip() for line in text.splitlines() if line.startswith("# ")), "")
    sentence = re.split(r"(?<=[.:;])\s", first_paragraph(text), maxsplit=1)[0].rstrip(":;")
    return title, sentence


def page_description(text: str) -> str:
    """What a search engine shows under a page's title: its first sentence, or, where that sentence is short (under
    50 characters) or breaks off at a colon, the first paragraph up to 160 characters."""
    paragraph = first_paragraph(text)
    sentence = re.split(r"(?<=[.:;])\s", paragraph, maxsplit=1)[0]
    if len(sentence) >= 50 and sentence.endswith("."):
        return sentence
    return textwrap.shorten(paragraph, 160, placeholder=" ...")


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
        target.write_text(with_source(rewritten(text, page, arguments.repository), page, page_description(text)),
                          encoding="utf-8")
        title, sentence = title_and_sentence(text)
        entries.append((page.relative_to(DOCS).with_suffix(".html").as_posix(), title, sentence))

    # What the pages show and is not a page (a picture, a recording's clip) goes where it stands.
    for asset in sorted(path for path in DOCS.rglob("*") if path.is_file() and path.suffix != ".md"):
        target = out / asset.relative_to(DOCS)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(asset, target)

    readme = (REPO / "README.md").read_text(encoding="utf-8")
    front = with_source(rewritten(readme, REPO / "README.md", arguments.repository), REPO / "README.md")
    (out / "index.md").write_text(front, encoding="utf-8")
    (out / "_layouts").mkdir()
    (out / "_layouts" / "default.html").write_text(LAYOUT.replace("REPOSITORY", arguments.repository),
                                                   encoding="utf-8")
    name, _ = title_and_sentence(readme)
    description = next(paragraph for paragraph in readme.split("\n\n") if paragraph.startswith("An autonomous UAV"))
    description = " ".join(description.split())

    (out / "_config.yml").write_text(
        f"title: {name}\n"
        f"tagline: {TAGLINE}\n"
        f"description: >-\n  {description.split('. ')[0]}.\n"
        f"url: {site.rsplit('/', 1)[0] if site.count('/') > 2 else site}\n"
        f"baseurl: {'/' + site.rsplit('/', 1)[1] if site.count('/') > 2 else ''}\n"
        "theme: jekyll-theme-primer\n"
        "plugins:\n  - jekyll-sitemap\n  - jekyll-relative-links\n  - jekyll-optional-front-matter\n"
        "  - jekyll-titles-from-headings\n"
        "relative_links:\n  enabled: true\n  collections: false\n"
        "titles_from_headings:\n  strip_title: false\n"
        + "".join(f"defaults:\n  - scope:\n      path: {json.dumps(found.name)}\n    values:\n      sitemap: false\n"
                  for found in sorted(DOCS.glob(VERIFICATION))),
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
    print(f"docs_site: {len(pages)} pages, index.md, llms.txt, the layout and _config.yml in {out}")


if __name__ == "__main__":
    main()
