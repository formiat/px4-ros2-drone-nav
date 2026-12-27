"""The rule index (docs/rule_index.md, roadmap item 52) holds every rule K of the specification: its kind, its
place in the code, its test and, for a rule of execution, the signature a flight's records show."""
from __future__ import annotations

import os
import re
import subprocess
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
INDEX = Path(os.environ.get("RULE_INDEX", REPOSITORY / "docs" / "rule_index.md"))
SPECIFICATION = REPOSITORY / "docs" / "specification.md"
KINDS = {"execution", "acceptance", "tool", "document"}
ITEM = re.compile(r"`([^`]+)`")
PATH = re.compile(r"`([^`]+)`(?: \(`([^`]+)`\))?")
TRACK_WRITER = REPOSITORY / "drone_city_nav" / "src" / "runtime" / "ros" / "production_mppi_diagnostics.cpp"


def rows() -> dict[str, list[str]]:
    table = {}
    for line in INDEX.read_text(encoding="utf-8").split("\n"):
        cells = [cell.strip() for cell in line.split("|")]
        if len(cells) >= 8 and re.fullmatch(r"K\d+", cells[1]):
            assert cells[1] not in table, f"{cells[1]} has two rows"
            table[cells[1]] = cells[1:8]
    return table


def sources() -> str:
    files = subprocess.run(
        ["git", "ls-files", "drone_city_nav/src", "drone_city_nav/include", "flight_supervisor/src",
         "drone_fault_relays/src"], cwd=REPOSITORY, capture_output=True, text=True, check=True).stdout.split("\n")
    return "\n".join((REPOSITORY / name).read_text(encoding="utf-8", errors="replace")
                     for name in files if name.endswith((".cpp", ".hpp", ".rs")))


class RuleIndexTest(unittest.TestCase):
    def test_every_rule_of_the_specification_has_one_row(self) -> None:
        specified = re.findall(r"^\| (K\d+) \|", SPECIFICATION.read_text(encoding="utf-8"), re.M)
        self.assertEqual(len(specified), len(set(specified)))
        self.assertEqual(sorted(specified), sorted(rows()))

    def test_every_row_names_a_kind_and_files_that_exist(self) -> None:
        for rule, (_, kind, code, test, _, _, _) in rows().items():
            with self.subTest(rule=rule):
                self.assertIn(kind, KINDS)
                for cell in (code, test):
                    for path, symbol in PATH.findall(cell):
                        file = REPOSITORY / path
                        self.assertTrue(file.is_file(), f"{rule}: no file {path}")
                        if symbol:
                            self.assertIn(symbol.split("::")[-1], file.read_text(encoding="utf-8", errors="replace"),
                                          f"{rule}: no {symbol} in {path}")
                if kind == "execution":
                    self.assertNotEqual("-", code, f"{rule}: a rule of execution names its code")

    def test_every_rule_of_execution_has_a_signature_the_code_prints(self) -> None:
        table = rows()
        text = sources()
        track = TRACK_WRITER.read_text(encoding="utf-8")
        for rule, (_, kind, _, _, signature, _, _) in table.items():
            items = ITEM.findall(signature)
            with self.subTest(rule=rule):
                if kind != "execution":
                    self.assertEqual("-", signature, f"{rule}: only a rule of execution is counted")
                    continue
                self.assertTrue(items, f"{rule}: a rule of execution has a signature")
                for item in items:
                    words = item.split(" ")
                    if words[0] == "log":
                        self.assertIn(words[1], text, item)
                        for token in words[2:]:
                            self.assertIn(token.rstrip("*").split("=")[0], text, item)
                    elif words[0] == "field":
                        self.assertEqual(">", words[3], item)
                        float(words[4])
                        self.assertIn(words[1], text, item)
                        self.assertIn(f"{words[2]}=", text, item)
                    elif words[0] == "value":
                        self.assertIn(f'"{words[1]}"', text, item)
                    elif words[0] == "track":
                        self.assertIn(words[2], ("==", ">", "<"), item)
                        self.assertEqual(4, len(words), item)
                        self.assertIn(f'\\"{words[1]}\\":', track, item)
                    elif words[0] == "shared":
                        other = table.get(words[1])
                        self.assertIsNotNone(other, item)
                        self.assertEqual("execution", other[1], item)
                        self.assertFalse(any(text_.startswith("shared ") for text_ in ITEM.findall(other[4])), item)
                    else:
                        self.fail(f"{rule}: no such signature form: {item}")

    def test_the_specification_and_the_architecture_point_to_the_index(self) -> None:
        for document in ("specification.md", "architecture.md", "guide/architecture_map.md"):
            self.assertIn("rule_index.md", (REPOSITORY / "docs" / document).read_text(encoding="utf-8"), document)


if __name__ == "__main__":
    unittest.main()
