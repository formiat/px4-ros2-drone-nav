#!/usr/bin/env python3
"""rule_activity.py [--jobs N] [--index docs/rule_index.md] [--runs log/runs] [--out FILE] [--write-index] [RUN...]:
in how many kept flights each rule of execution acted, by its signature in the rule index (docs/rule_index.md).

Every flight's ROS log (ros_drone_nav.log) and tick record (mppi/mppi_track.jsonl) are read once; a rule acted in a
flight when any item of its signature is met there. The flights are read on all the cores but two (--jobs); the
batch's start, total and count are logged to stderr. Output: one row a rule: its signature, the flights it acted
in, how many of them were counted, the flights whose records could show the signature at all (its line with its
field, or its field of the tick record, whatever the value: a flight of a code older than the signature shows
neither), the lines or ticks, the sensor sets and the worlds; then the flights read by set.
A counted flight is one a series' journal (log/tools/journal/world_series_*.txt) names VALID, or, outside a series,
one whose mission check (log/tools/run_<run>.log) printed its lines and no VOID line.
--write-index writes each rule's count into the index's column Flights ("N of M" where the signature is readable in
M flights and the rule acted in N of them; a bare N for a line the event alone prints) and the date under its
table."""
from __future__ import annotations

import argparse
import json
import multiprocessing
import os
import re
import sys
import time
from pathlib import Path

ITEM = re.compile(r"`([^`]+)`")
NUMBER = re.compile(r"-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?")


def read_index(path: Path) -> dict[str, dict]:
    """rule -> {kind, items}; an item is a tuple by its form (see the index's legend)."""
    rules = {}
    for line in path.read_text(encoding="utf-8").split("\n"):
        cells = [cell.strip() for cell in line.split("|")]
        if len(cells) < 7 or not re.fullmatch(r"K\d+", cells[1]):
            continue
        items = []
        for text in ITEM.findall(cells[5]):
            words = text.split(" ")
            if words[0] == "log":
                items.append(("log", words[1], tuple(words[2:])))
            elif words[0] == "field":
                items.append(("field", words[1], words[2], float(words[4])))
            elif words[0] == "value":
                items.append(("value", words[1]))
            elif words[0] == "track":
                items.append(("track", words[1], words[2], words[3] if len(words) > 3 else ""))
            elif words[0] == "shared":
                items.append(("shared", words[1]))
        rules[cells[1]] = {"kind": cells[2], "items": items, "signature": cells[5]}
    return rules


def token_met(token: str, fields: list[str]) -> bool:
    if token.endswith("*"):
        return any(field.startswith(token[:-1]) for field in fields)
    return token in fields


def read_flight(job: tuple[str, str, dict]) -> dict:
    run, directory, rules, valid = job
    acted: dict[str, int] = {}
    readable: set[str] = set()
    by_name: dict[str, list[tuple[str, tuple]]] = {}
    values: dict[str, list[str]] = {}
    track: list[tuple[str, tuple]] = []
    for rule, entry in rules.items():
        for item in entry["items"]:
            if item[0] in ("log", "field"):
                by_name.setdefault(item[1], []).append((rule, item))
            elif item[0] == "value":
                values.setdefault(item[1], []).append(rule)
            elif item[0] == "track":
                track.append((rule, item))
    log = Path(directory) / "ros_drone_nav.log"
    lines = 0
    try:
        with log.open(encoding="utf-8", errors="replace") as stream:
            for line in stream:
                lines += 1
                at = line.find("]: ")
                if at < 0:
                    continue
                message = line[at + 3:].rstrip("\n")
                name = message.split(" ", 1)[0]
                if values:
                    for token, token_rules in values.items():
                        if "=" + token in message:
                            for rule in token_rules:
                                acted[rule] = acted.get(rule, 0) + 1
                wanted = by_name.get(name)
                if not wanted:
                    continue
                fields = message.split(" ")[1:]
                for rule, item in wanted:
                    if item[0] == "log":
                        if all(token_met(token, fields) for token in item[2]):
                            acted[rule] = acted.get(rule, 0) + 1
                        keys = [token.split("=", 1)[0] + "=" for token in item[2] if "=" in token]
                        if keys and all(any(field.startswith(key) for field in fields) for key in keys):
                            readable.add(rule)
                    else:
                        prefix = item[2] + "="
                        for field in fields:
                            if field.startswith(prefix):
                                readable.add(rule)
                                number = NUMBER.match(field[len(prefix):])
                                if number and float(number.group(0)) > item[3]:
                                    acted[rule] = acted.get(rule, 0) + 1
                                break
    except OSError:
        return {"run": run, "read": False}
    ticks = 0
    record = Path(directory) / "mppi" / "mppi_track.jsonl"
    if track and record.is_file():
        tests = []
        for rule, item in track:
            key, op, value = item[1], item[2], item[3]
            if op == "present":
                tests.append((rule, f'"{key}":', None))
            elif op == "==":
                literal = value if value in ("true", "false") or NUMBER.fullmatch(value) else f'"{value}"'
                tests.append((rule, f'"{key}":{literal}', None))
            else:
                tests.append((rule, f'"{key}":', float(value)))
        with record.open(encoding="utf-8", errors="replace") as stream:
            for line in stream:
                ticks += 1
                for rule, needle, beyond in tests:
                    if ticks == 1 and needle.split(":", 1)[0] + ":" in line:
                        readable.add(rule)
                    at = line.find(needle)
                    if at < 0:
                        continue
                    if beyond is None:
                        end = line[at + len(needle):at + len(needle) + 1]
                        if needle.endswith(":") or end in (",", "}"):
                            acted[rule] = acted.get(rule, 0) + 1
                    else:
                        number = NUMBER.match(line[at + len(needle):])
                        if number and float(number.group(0)) > beyond:
                            acted[rule] = acted.get(rule, 0) + 1
    sensor, world = "?", "?"
    try:
        manifest = json.loads((Path(directory) / "manifest.json").read_text(encoding="utf-8"))
        overrides = manifest.get("effective_overrides", {})
        sensor = overrides.get("NAVIGATION_SENSOR_PROFILE", "?")
        scenario = (manifest.get("mission", {}).get("scenario") or {}).get("path", "")
        world = re.sub(r"(_point_to_point)?_scenario\.json$", "", Path(scenario).name) or "?"
    except (OSError, ValueError):
        pass
    counted = valid
    if counted is None:
        try:
            text = (Path(directory).parent.parent / "tools" / f"run_{run}.log").read_text(encoding="utf-8",
                                                                                           errors="replace")
            counted = "\nVOID: " not in "\n" + text and ("\nOK: " in text or "\nFAIL: " in text)
        except OSError:
            counted = False
    return {"run": run, "read": True, "lines": lines, "ticks": ticks, "acted": acted, "readable": readable,
            "set": sensor, "world": world, "counted": counted}


def series_verdicts(journals: Path) -> dict[str, bool]:
    """run -> whether a series counted it: the last word a series' journal says of the run."""
    verdicts: dict[str, bool] = {}
    for journal in sorted(journals.glob("world_series_*.txt")):
        for run, word in re.findall(r"\b(r\d+) (VALID|VOID|WATCHDOG)\b", journal.read_text(encoding="utf-8",
                                                                                        errors="replace")):
            verdicts[run] = word == "VALID"
    return verdicts


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 4) - 2))
    parser.add_argument("--index", type=Path, default=Path("docs/rule_index.md"))
    parser.add_argument("--runs", type=Path, default=Path("log/runs"))
    parser.add_argument("--journals", type=Path, default=Path("log/tools/journal"))
    parser.add_argument("--out", type=Path)
    parser.add_argument("--write-index", action="store_true",
                        help="write each rule's count into the index's column Flights and the date under the table")
    parser.add_argument("run", nargs="*")
    args = parser.parse_args()
    rules = read_index(args.index)
    counted_rules = {rule: {"items": entry["items"]} for rule, entry in rules.items() if entry["items"]}
    names = args.run or sorted((entry.name for entry in args.runs.iterdir() if entry.is_dir()),
                               key=lambda name: int(name[1:]) if name[1:].isdigit() else 0)
    verdicts = series_verdicts(args.journals)
    jobs = [(name, str(args.runs / name), counted_rules, verdicts.get(name)) for name in names]
    started = time.time()
    print(f"RULE_ACTIVITY start {time.strftime('%F %T')} flights {len(jobs)} rules {len(counted_rules)} jobs {args.jobs}",
          file=sys.stderr, flush=True)
    flights = []
    with multiprocessing.Pool(args.jobs) as pool:
        for done, flight in enumerate(pool.imap_unordered(read_flight, jobs, chunksize=1), start=1):
            flights.append(flight)
            if done % 25 == 0 or done == len(jobs):
                print(f"RULE_ACTIVITY {done} of {len(jobs)} in {time.time() - started:.0f} s", file=sys.stderr, flush=True)
    read = [flight for flight in flights if flight["read"]]
    counted = [flight for flight in read if flight["counted"]]
    out = [f"Flights read: {len(read)} of {len(jobs)}; counted (VALID in a series, or a mission check with no VOID "
           f"line): {len(counted)}.", ""]
    out.append("| Rule | Kind | Signature | Acted in flights | Of them counted | Signature readable in flights "
               "| Lines or ticks | Sensor sets | Worlds |")
    out.append("|---|---|---|---|---|---|---|---|---|")
    def flights_of(rule: str, pool_: list[dict]) -> list[dict]:
        entry = rules[rule]
        own = [item for item in entry["items"] if item[0] != "shared"]
        shared = [item[1] for item in entry["items"] if item[0] == "shared"]
        return [flight for flight in pool_
                if (own and flight["acted"].get(rule, 0) > 0) or any(flight["acted"].get(other, 0) > 0 for other in shared)]
    cell: dict[str, str] = {}
    for rule, entry in rules.items():
        if not entry["items"]:
            out.append(f"| {rule} | {entry['kind']} | - | - | - | - | - | - | - |")
            cell[rule] = "-"
            continue
        shared = [item[1] for item in entry["items"] if item[0] == "shared"]
        readable = sum(1 for flight in read
                       if rule in flight["readable"] or any(other in flight["readable"] for other in shared))
        acted = flights_of(rule, read)
        # A line printed only by the event says nothing of the flights it is absent from: a bare count then.
        kinds = {item[0] for other in [rule, *shared] for item in rules[other]["items"]}
        measured = readable > len(acted) or bool(kinds & {"field", "track"})
        cell[rule] = f"{len(acted)} of {readable}" if measured else str(len(acted))
        sets: dict[str, int] = {}
        worlds: dict[str, int] = {}
        for flight in acted:
            sets[flight["set"]] = sets.get(flight["set"], 0) + 1
            worlds[flight["world"]] = worlds.get(flight["world"], 0) + 1
        total = sum(flight["acted"].get(rule, 0) for flight in read)
        out.append(f"| {rule} | {entry['kind']} | {entry['signature']} | {len(acted)} | "
                   f"{len(flights_of(rule, counted))} | "
                   f"{max(readable, len(acted))} | {total} | "
                   + ", ".join(f"{name} {count}" for name, count in sorted(sets.items())) + " | "
                   + ", ".join(f"{name} {count}" for name, count in sorted(worlds.items(), key=lambda item: -item[1])[:6])
                   + " |")
    sets_read: dict[str, int] = {}
    for flight in read:
        sets_read[flight["set"]] = sets_read.get(flight["set"], 0) + 1
    out.append("")
    out.append("Flights read by sensor set: " + ", ".join(f"{name} {count}" for name, count in sorted(sets_read.items())) + ".")
    text = "\n".join(out) + "\n"
    if args.write_index:
        lines = args.index.read_text(encoding="utf-8").split("\n")
        for number, line in enumerate(lines):
            cells = line.split("|")
            if len(cells) < 9 or not re.fullmatch(r"K\d+", cells[1].strip()):
                if line.startswith("Counted on "):
                    lines[number] = (f"Counted on {time.strftime('%F')} over {len(read)} kept flights "
                                     f"({len(counted)} of them counted flights).")
                continue
            rule = cells[1].strip()
            cells[6] = f" {cell[rule]} "
            lines[number] = "|".join(cells)
        args.index.write_text("\n".join(lines), encoding="utf-8")
    if args.out:
        args.out.write_text(text, encoding="utf-8")
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
