#!/usr/bin/env python3
"""world_licences.py [ENVIRONMENT...]: what each world loads today, and under which licence it is recorded.

Roadmap item 57, stage 0: before the worlds are handed to another stack, every model a world loads is read
against the licence the repository records for it. A world's own report of what it loaded is the materializer's
(`external/environment-artifacts/derived/<environment>/runtime/materialization_{sensor,gui,collision}.json`:
the model files, the meshes and the visual resources by their Fuel paths, and `visual_resources.json`); the
record is the committed inventory of the released bundle (`environments/licenses/<environment>.json`) and, for
the manifest's `visual_dependencies` (`environments/environment_manifest.yaml`: models the preparation
downloads from Fuel on the user's machine and no bundle carries), the licences read from Fuel's metadata
(`environments/licenses/visual_dependencies.json`). One Markdown table an environment (the four flown
worlds unless named), one row a resource: the version loaded against the version recorded, the licence, how
it reaches a user, and whether it may be redistributed; then one line of the world's verdict. A resource the
world loads and nothing records is `NOT RECORDED` and makes the exit status 1.
"""
from __future__ import annotations

import json
import re
import sys
import time
from collections import defaultdict
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
FLOWN = ("urban_circuit_practice_01", "cave_circuit_practice_01", "finals_prize_round_world_07", "open_sky_baylands")
RESOURCE = re.compile(r"fuel\.(?:gazebosim|ignitionrobotics)\.org/([^/]+)/(?:models|worlds)/([^/]+)/(\d+)/", re.IGNORECASE)
REDISTRIBUTABLE = {"CC-BY-4.0": "yes, with attribution", "CC0-1.0": "yes", "Apache-2.0": "yes, with the notice"}


def key(owner: str, name: str) -> tuple[str, str]:
    return owner.lower(), name.replace("%20", " ").lower()


def loaded_resources(runtime: Path) -> tuple[dict[tuple[str, str], dict], list[str]]:
    loaded: dict[tuple[str, str], dict] = defaultdict(lambda: {"versions": set(), "sdf": 0, "mesh": 0, "texture": 0})
    outside: list[str] = []
    for mode in ("sensor", "gui", "collision"):
        report = json.loads((runtime / f"materialization_{mode}.json").read_text())
        for field, kind in (("model_files", "sdf"), ("mesh_files", "mesh"), ("visual_resource_files", "texture")):
            for path in report.get(field, []):
                match = RESOURCE.search(path)
                if match is None:
                    outside.append(path)
                    continue
                entry = loaded[key(match.group(1), match.group(2))]
                entry["versions"].add(int(match.group(3)))
                # One count a file: the three modes load the same models, the textures are the visual modes'.
                entry[kind] += 1 if mode == "sensor" or kind == "texture" else 0
    for resource in json.loads((runtime / "visual_resources.json").read_text()).get("resources", []):
        match = RESOURCE.search(resource["versioned_uri"])
        if match is not None:
            entry = loaded[key(match.group(1), match.group(2))]
            entry["versions"].add(int(match.group(3)))
            entry["texture"] += 1
    return loaded, sorted(set(outside))


def main() -> int:
    manifest = yaml.safe_load((ROOT / "environments/environment_manifest.yaml").read_text())
    environments = {environment["id"]: environment for environment in manifest["environments"]}
    names = sys.argv[1:] or list(FLOWN)
    fuel = json.loads((ROOT / "environments/licenses/visual_dependencies.json").read_text())
    read_from_fuel = {(key(resource["owner"], resource["name"]), resource["version"]): resource["license"]["spdx"]
                      for resource in fuel["resources"]}
    print(f"WORLD_LICENCES start {time.strftime('%F %T %z')} environments {len(names)}", file=sys.stderr)
    unrecorded = 0
    for done, name in enumerate(names, start=1):
        source = environments[name]["source"]
        inventory_path = source.get("license_inventory", {}).get("path")
        inventory = json.loads((ROOT / inventory_path).read_text())["resources"] if inventory_path else []
        recorded = {key(resource["owner"], resource["name"]): resource for resource in inventory}
        downloaded = {key(dependency["owner"], dependency["model"]): dependency
                      for dependency in source.get("visual_dependencies", [])}
        loaded, outside = loaded_resources(ROOT / "external/environment-artifacts/derived" / name / "runtime")
        print(f"\n### `{name}`\n")
        print(f"The world: {source['url']}, version {source['version']}, {source['license']['spdx']} "
              f"({source['license']['attribution']}). Recorded in the bundle's inventory: {len(recorded)}; the "
              f"manifest's visual dependencies: {len(downloaded)}; loaded today: {len(loaded)}; paths outside "
              f"Fuel: {len(outside)}.\n")
        print("| Resource | Owner | Version loaded | Version recorded | Licence | Files loaded (SDF, meshes, textures) | Reaches a user | Redistributable |")
        print("|---|---|---|---|---|---|---|---|")
        differing = 0
        missing = 0
        for resource in sorted(set(recorded) | set(downloaded) | set(loaded)):
            row = recorded.get(resource)
            dependency = downloaded.get(resource)
            use = loaded.get(resource)
            versions = ", ".join(str(version) for version in sorted(use["versions"])) if use else "-"
            files = f"{use['sdf']}, {use['mesh']}, {use['texture']}" if use else "none (named by the world's file alone)"
            if row is not None:
                version, licence, way = row["version"], row["license"]["spdx"], "in the released bundle"
                verdict = REDISTRIBUTABLE.get(licence, "not found")
                label, owner = row["name"], row["owner"]
            elif dependency is not None:
                version = dependency["version"]
                licence = read_from_fuel.get((resource, version), "NOT RECORDED")
                way = "downloaded from Fuel by the preparation"
                verdict = REDISTRIBUTABLE.get(licence, "not found")
                missing += licence == "NOT RECORDED"
                label, owner = dependency["model"], dependency["owner"]
            else:
                version, licence, way, verdict = "-", "NOT RECORDED", "-", "not found"
                label, owner = resource[1], resource[0]
                missing += 1
            differing += bool(use) and row is not None and row["kind"] == "model" and use["versions"] != {version}
            print(f"| {label} | {owner} | {versions} | {version} | {licence} | {files} | {way} | {verdict} |")
        for path in outside:
            print(f"- outside Fuel: `{path}`")
        print(f"\nIn one line: {len(loaded)} resources loaded, {missing} of them recorded nowhere, {differing} at a "
              f"version other than the recorded one.")
        unrecorded += missing + len(outside)
        print(f"WORLD_LICENCES done {done} of {len(names)}: {name}", file=sys.stderr)
    return 1 if unrecorded else 0


if __name__ == "__main__":
    sys.exit(main())
