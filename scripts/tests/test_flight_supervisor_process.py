"""The flight supervisor is a process of its own (roadmap item 44, specification K104): the
executable the build installs starts alone, with no node of the stack beside it, says its
state on its MAVLink link, answers a station's commands and ends on a signal. The test
stands where the autopilot's onboard link does and speaks the station's frames
(scripts/mavlink_station.py), so the station's framing is read by the supervisor's own."""
import os
import signal
import socket
import struct
import subprocess
import sys
import time
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPOSITORY / "scripts"))
import mavlink_station as station  # noqa: E402

BINARY = REPOSITORY / "install/flight_supervisor/lib/flight_supervisor/flight_supervisor"
ARM_DISARM = 400
ACCEPTED, UNSUPPORTED = 0, 3


class FlightSupervisorProcessTest(unittest.TestCase):
    def test_it_starts_alone_says_its_state_answers_and_ends_on_a_signal(self) -> None:
        link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        link.bind(("127.0.0.1", 0))
        link.settimeout(0.2)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as free:
            free.bind(("127.0.0.1", 0))
            port = free.getsockname()[1]
        # A ROS domain of its own: the test's supervisor declares nothing to a stack that may run beside it.
        process = subprocess.Popen(
            ["bash", "-c", f"source '{REPOSITORY}/install/setup.bash' && exec '{BINARY}' --ros-args "
                           f"-p mavlink_bind_address:=127.0.0.1:{port}"],
            env={**os.environ, "ROS_DOMAIN_ID": "97"}, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            # As a launch started from a shell's background job hands it over: SIGINT ignored.
            preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN))
        try:
            arming = station.frame(2, station.STATION, station.COMMAND_LONG,
                                   struct.pack("<7fHBBB", 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, ARM_DISARM, 1,
                                               station.SUPERVISOR_COMPONENT, 0))
            said: dict[str, list[str]] = {}
            deadline = time.monotonic() + 30.0
            while time.monotonic() < deadline and not (
                    {"supervisor", "rung", "cause"} <= said.keys() and len(said.get("ack", [])) >= 2):
                # Said again until answered: the supervisor's socket may not be bound yet.
                for message in (station.heartbeat(0), station.command(1, 1, "stop"), arming):
                    link.sendto(message, ("127.0.0.1", port))
                try:
                    while True:
                        for heard in station.frames(link.recv(4096)):
                            what = station.heard(*heard)
                            if what is not None and what[1] not in said.setdefault(what[0], []):
                                said[what[0]].append(what[1])
                except socket.timeout:
                    pass
            self.assertIsNone(process.poll(), "the supervisor ended by itself")
            self.assertIn("supervisor", said, f"no heartbeat of the supervisor: {said}")
            # Nothing of the stack runs: no process was ever heard, so no rung is declared.
            self.assertEqual(said.get("rung"), ["0"])
            self.assertEqual(said.get("cause"), ["0"])
            self.assertIn(f"command={station.LONG_COMMANDS['stop']} result={ACCEPTED}", said["ack"])
            # An arming is never accepted (specification K29).
            self.assertIn(f"command={ARM_DISARM} result={UNSUPPORTED}", said["ack"])
            # The command reaches a subscriber of the operator's channel with the channel's own
            # quality of service (K31), as the mission monitor's and the offboard's are: r4955's
            # `home` of a lost station was published volatile and heard by nobody.
            channel = subprocess.run(
                ["bash", "-c", f"source '{REPOSITORY}/install/setup.bash' && exec timeout 20 ros2 topic echo "
                               "--no-daemon --once --qos-reliability reliable --qos-durability transient_local "
                               "--qos-depth 10 /drone_city_nav/operator_command std_msgs/msg/String"],
                env={**os.environ, "ROS_DOMAIN_ID": "97"}, capture_output=True, text=True, check=False)
            self.assertIn("data: stop", channel.stdout, channel.stderr)
            process.send_signal(signal.SIGINT)
            self.assertEqual(process.wait(timeout=10.0), 0, "the supervisor did not end cleanly on SIGINT")
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
            link.close()
            output = process.stdout.read().decode(errors="replace")
            process.stdout.close()
        self.assertIn("FLIGHT_SUPERVISOR started", output)
        self.assertIn("FLIGHT_SUPERVISOR station=heard", output)

    def test_the_monitors_silence_after_the_landing_it_reported_is_no_rung(self) -> None:
        # r4973: the mission monitor ends with its mission and its process took 6 s to go; the
        # supervisor declared rungs 1 and 2 for it over a landed and disarmed vehicle.
        environment = {**os.environ, "ROS_DOMAIN_ID": "98"}
        link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        link.bind(("127.0.0.1", 0))
        link.settimeout(0.2)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as free:
            free.bind(("127.0.0.1", 0))
            port = free.getsockname()[1]
        process = subprocess.Popen(
            ["bash", "-c", f"source '{REPOSITORY}/install/setup.bash' && exec '{BINARY}' --ros-args "
                           f"-p mavlink_bind_address:=127.0.0.1:{port}"],
            env=environment, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

        def rungs(seconds: float) -> list[str]:
            """Every rung the supervisor says on its link for `seconds`, in order."""
            said = []
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                # The supervisor speaks to where its link was last heard from.
                link.sendto(station.heartbeat(0), ("127.0.0.1", port))
                try:
                    while time.monotonic() < deadline:
                        for heard in station.frames(link.recv(4096)):
                            what = station.heard(*heard)
                            if what is not None and what[0] == "rung":
                                said.append(what[1])
                except socket.timeout:
                    pass
            return said

        def publish(arguments: str) -> None:
            subprocess.run(
                ["bash", "-c", f"source '{REPOSITORY}/install/setup.bash' && exec timeout 20 ros2 topic pub "
                               f"{arguments}"],
                env=environment, capture_output=True, check=True)

        monitor = "--times 5 -r 10 /drone_city_nav/way_home_estimate_s std_msgs/msg/Float64 '{data: 1.0}'"
        try:
            deadline = time.monotonic() + 30.0
            while time.monotonic() < deadline and not rungs(0.5):
                pass
            # The monitor heard and then silent is a rung, as any watched process's silence is.
            publish(monitor)
            self.assertIn("1", rungs(2.5))
            # The landing it reported with the vehicle disarmed ends the watch: the rung is left,
            # and what the ending monitor still says does not begin it again.
            publish("--once --qos-reliability reliable --qos-durability transient_local --qos-depth 50 "
                    "/drone_city_nav/mission_events std_msgs/msg/String "
                    "'{data: \"MISSION_LANDED disarmed=true\"}'")
            publish(monitor)
            rungs(0.5)
            after = rungs(2.5)
            self.assertTrue(after, "the supervisor fell silent")
            self.assertEqual(set(after), {"0"})
        finally:
            process.kill()
            process.wait()
            link.close()

    def operators_channel_after(self, steps: list[str], commands: list[int]) -> str:
        """The station's steps sent to a supervisor of its own until each of the commands is acknowledged as
        accepted; what the operator's channel then holds."""
        environment = {**os.environ, "ROS_DOMAIN_ID": "99"}
        link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        link.bind(("127.0.0.1", 0))
        link.settimeout(0.2)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as free:
            free.bind(("127.0.0.1", 0))
            port = free.getsockname()[1]
        process = subprocess.Popen(
            ["bash", "-c", f"source '{REPOSITORY}/install/setup.bash' && exec '{BINARY}' --ros-args "
                           f"-p mavlink_bind_address:=127.0.0.1:{port}"],
            env=environment, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            acknowledged: list[str] = []
            deadline = time.monotonic() + 30.0
            while time.monotonic() < deadline and len(acknowledged) < len(steps):
                for sequence, step in enumerate(steps):
                    link.sendto(station.command(sequence, 1, step), ("127.0.0.1", port))
                try:
                    while True:
                        for heard in station.frames(link.recv(4096)):
                            what = station.heard(*heard)
                            if what is not None and what[0] == "ack" and what[1] not in acknowledged:
                                acknowledged.append(what[1])
                except socket.timeout:
                    pass
            for command in commands:
                self.assertIn(f"command={command} result={ACCEPTED}", acknowledged)
            channel = subprocess.run(
                ["bash", "-c", f"source '{REPOSITORY}/install/setup.bash' && exec timeout 20 ros2 topic echo "
                               "--no-daemon --once --qos-reliability reliable --qos-durability transient_local "
                               "--qos-depth 10 /drone_city_nav/operator_command std_msgs/msg/String"],
                env=environment, capture_output=True, text=True, check=False)
            return channel.stdout + channel.stderr
        finally:
            process.kill()
            process.wait()
            link.close()

    def test_a_patrol_reaches_the_operators_channel_once_its_route_is_whole(self) -> None:
        # Roadmap item 47: the station's steps of a patrol, each waypoint kept and acknowledged, then
        # the patrol, passed with the whole route.
        steps = station.steps("patrol:3:0:2.5,62.25,-4.75:0,0,-2")
        self.assertEqual(steps, ["waypoint:0:2:2.5,62.25,-4.75", "waypoint:1:2:0,0,-2", "laps:3:0:2"])
        channel = self.operators_channel_after(steps, [station.PATROL_WAYPOINT, station.PATROL])
        self.assertIn("data: patrol 3 0.0", channel)

    def test_an_inspection_reaches_the_operators_channel_as_its_boxs_corners(self) -> None:
        # Roadmap item 47: the station's inspection, the box's centre and half-extents north, east and down,
        # passed as its corners in the map frame (the supervisor's default frame: the origin at 54, 54, 0, north
        # along the map's x) and the distance.
        steps = station.steps("inspect:9,3,-12:3,0.75,2:1.5")
        self.assertEqual(steps, ["inspect:9,3,-12:3,0.75,2:1.5"])
        channel = self.operators_channel_after(steps, [station.INSPECT])
        self.assertIn("data: inspect 60.000 56.250 10.000 66.000 57.750 14.000 1.500", channel)

    def test_an_inspections_face_reaches_the_operators_channel_after_its_box(self) -> None:
        # The owner's rule of 2026-12-18: the face the operator means, its normal sent first and kept, goes
        # with the inspection, in the map frame and of unit length (two metres south: the map's -x here).
        steps = station.steps("inspect:9,3,-12:3,0.75,2:1.5:-2,0,0")
        self.assertEqual(steps, ["face:-2,0,0", "inspect:9,3,-12:3,0.75,2:1.5"])
        channel = self.operators_channel_after(steps, [station.INSPECT_FACE, station.INSPECT])
        self.assertIn("data: inspect 60.000 56.250 10.000 66.000 57.750 14.000 1.500 -1.000 0.000 0.000", channel)

if __name__ == "__main__":
    unittest.main()
