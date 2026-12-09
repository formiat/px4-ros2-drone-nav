#!/usr/bin/env python3
"""scripts/container_run.sh gives the container the host's network and IPC namespaces unless FLIGHT_NAMESPACES asks
for its own (roadmap item 36, two flights at once on one host): the default arguments are the ones every flight so
far was flown with."""

from __future__ import annotations

import os
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

RUN = Path(__file__).resolve().parents[2] / "scripts" / "container_run.sh"
# A docker that answers the runtime question and prints what it is asked to run, and the driver's tool the script
# looks for: neither exists on a CI runner.
FAKE_DOCKER = """#!/usr/bin/env bash
if [ "$1" = info ]; then echo '{"nvidia":{}}'; exit 0; fi
printf '%s\\n' "$@"
"""


def docker_arguments(namespaces: str | None) -> subprocess.CompletedProcess[str]:
    with tempfile.TemporaryDirectory() as directory:
        for name, text in (("docker", FAKE_DOCKER), ("nvidia-smi", "#!/usr/bin/env bash\n")):
            tool = Path(directory) / name
            tool.write_text(text)
            tool.chmod(tool.stat().st_mode | stat.S_IXUSR)
        environment = {key: value for key, value in os.environ.items() if key != "FLIGHT_NAMESPACES"}
        environment["PATH"] = f"{directory}:{environment['PATH']}"
        if namespaces is not None:
            environment["FLIGHT_NAMESPACES"] = namespaces
        return subprocess.run(["bash", str(RUN), "true"], env=environment, capture_output=True, text=True,
                              check=False, stdin=subprocess.DEVNULL)


def following(arguments: list[str], option: str) -> str:
    return arguments[arguments.index(option) + 1]


class FlightNamespacesTest(unittest.TestCase):
    def test_by_default_the_container_shares_the_hosts_network_and_ipc(self) -> None:
        for namespaces in (None, "host"):
            result = docker_arguments(namespaces)
            self.assertEqual(result.returncode, 0, result.stderr)
            arguments = result.stdout.splitlines()
            self.assertEqual(following(arguments, "--network"), "host")
            self.assertEqual(following(arguments, "--ipc"), "host")
            self.assertNotIn("--shm-size", arguments)

    def test_private_namespaces_leave_loopback_and_a_shared_memory_of_their_own(self) -> None:
        result = docker_arguments("private")
        self.assertEqual(result.returncode, 0, result.stderr)
        arguments = result.stdout.splitlines()
        self.assertEqual(following(arguments, "--network"), "none")
        self.assertEqual(following(arguments, "--ipc"), "private")
        self.assertEqual(following(arguments, "--shm-size"), "8g")
        self.assertEqual(arguments.count("--network"), 1)
        self.assertEqual(arguments.count("--ipc"), 1)

    def test_the_flight_is_told_its_namespaces_and_its_manifest_records_them(self) -> None:
        self.assertIn("--env\nFLIGHT_NAMESPACES\n", docker_arguments("private").stdout)
        self.assertNotIn("FLIGHT_NAMESPACES", docker_arguments(None).stdout)
        evidence = (RUN.parent / "runtime_evidence_runtime.sh").read_text()
        self.assertIn("    FLIGHT_NAMESPACES \\\n", evidence)

    def test_another_word_is_refused_before_any_container(self) -> None:
        result = docker_arguments("isolated")
        self.assertEqual(result.returncode, 2)
        self.assertEqual(result.stdout, "")
        self.assertIn("FLIGHT_NAMESPACES", result.stderr)


if __name__ == "__main__":
    unittest.main()
