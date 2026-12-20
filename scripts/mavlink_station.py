"""The station's side of the flight supervisor's interface (docs/supervisor_interface.md),
for the evaluation pilot's scripted operator: a MAVLink system of its own (255/190) on
the autopilot's station link, which sends its heartbeat and the operator's commands to
the supervisor (component 191 of the vehicle's system) and records what the supervisor
answers. The handful of MAVLink 2 messages it needs are framed here, so that the tree
takes no MAVLink library for an evaluation component.
"""
from __future__ import annotations

import socket
import struct

STATION = (255, 190)
SUPERVISOR_COMPONENT = 191
HEARTBEAT, COMMAND_INT, COMMAND_LONG, COMMAND_ACK, NAMED_VALUE_INT, STATUSTEXT = 0, 75, 76, 77, 252, 253
# The definitions' checksum seeds and the messages' full lengths (common.xml).
CRC_EXTRA = {HEARTBEAT: 50, COMMAND_INT: 158, COMMAND_LONG: 152, COMMAND_ACK: 143, NAMED_VALUE_INT: 44,
             STATUSTEXT: 83}
LENGTH = {HEARTBEAT: 9, COMMAND_INT: 35, COMMAND_LONG: 33, COMMAND_ACK: 10, NAMED_VALUE_INT: 18, STATUSTEXT: 54}
# The interface's commands that are a COMMAND_LONG, by the operator's word.
LONG_COMMANDS = {"stop": 193, "land": 21, "home": 20}
REPOSITION = 192
# The patrol (roadmap item 47): its route's waypoints, then the patrol itself; the inspection.
PATROL_WAYPOINT, PATROL, INSPECT = 31000, 31010, 31006
# The inspection's face (MAV_CMD_USER_2): its normal, sent before the inspection that takes it.
INSPECT_FACE = 31011
REPEAT_AFTER_S = 1.0
ATTEMPTS = 5


def x25(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        tmp = byte ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def frame(sequence: int, sender: tuple[int, int], message_id: int, payload: bytes) -> bytes:
    header = struct.pack("<BBBBBBBHB", 0xFD, len(payload), 0, 0, sequence & 0xFF, sender[0], sender[1],
                         message_id & 0xFFFF, message_id >> 16)
    crc = x25(header[1:] + payload + bytes([CRC_EXTRA[message_id]]))
    return header + payload + struct.pack("<H", crc)


def frames(datagram: bytes) -> list[tuple[int, int, int, bytes]]:
    """Every known message of a datagram: (system, component, message id, payload at its full length)."""
    found = []
    at = 0
    while at + 12 <= len(datagram):
        if datagram[at] != 0xFD:
            at += 1
            continue
        length, incompatible = datagram[at + 1], datagram[at + 2]
        end = at + 10 + length
        message_id = int.from_bytes(datagram[at + 7:at + 10], "little")
        if end + 2 > len(datagram):
            break
        if message_id in CRC_EXTRA:
            crc = x25(datagram[at + 1:end] + bytes([CRC_EXTRA[message_id]]))
            if crc == int.from_bytes(datagram[end:end + 2], "little"):
                # MAVLink 2 cuts a payload's trailing zeros.
                payload = datagram[at + 10:end].ljust(LENGTH[message_id], b"\0")
                found.append((datagram[at + 5], datagram[at + 6], message_id, payload))
        at = end + 2 + (13 if incompatible & 1 else 0)
    return found


def heartbeat(sequence: int) -> bytes:
    # MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, MAV_STATE_ACTIVE.
    return frame(sequence, STATION, HEARTBEAT, struct.pack("<IBBBBB", 0, 6, 8, 0, 4, 3))


def steps(action: str) -> list[str]:
    """The commands an operator's word is sent as, one after another: a patrol
    (`patrol:LAPS:PERIOD:NORTH,EAST,DOWN:...`) is each of its route's waypoints, then the patrol; an inspection
    of one face (`inspect:CENTRE:HALF:DISTANCE:NORTH,EAST,DOWN`, the face's normal last) is the face, then the
    inspection."""
    if action.startswith("inspect:") and action.count(":") == 4:
        inspection, normal = action.rsplit(":", 1)
        return [f"face:{normal}", inspection]
    if not action.startswith("patrol:"):
        return [action]
    laps, period_s, *points = action[7:].split(":")
    return ([f"waypoint:{index}:{len(points)}:{point}" for index, point in enumerate(points)]
            + [f"laps:{laps}:{period_s}:{len(points)}"])


def command(sequence: int, system: int, action: str, confirmation: int = 0) -> bytes:
    """The operator's `stop`, `land`, `home` or `goal:NORTH,EAST,DOWN` (metres, the autopilot's local frame), a
    step of a patrol: `waypoint:INDEX:COUNT:NORTH,EAST,DOWN` and `laps:LAPS:PERIOD:COUNT`, or the inspection:
    `inspect:NORTH,EAST,DOWN:HALF_NORTH,HALF_EAST,HALF_DOWN:DISTANCE` (the box's centre and half-extents), before
    it `face:NORTH,EAST,DOWN` where one face is meant (its normal)."""
    if action.startswith("face:"):
        north, east, down = (float(value) for value in action[5:].split(","))
        return frame(sequence, STATION, COMMAND_LONG,
                     struct.pack("<7fHBBB", north, east, down, 0.0, 0.0, 0.0, 0.0, INSPECT_FACE, system,
                                 SUPERVISOR_COMPONENT, confirmation))
    if action.startswith("inspect:"):
        _, centre, half, distance_m = action.split(":")
        north_m, east_m, down_m = (float(value) for value in centre.split(","))
        half_north_m, half_east_m, half_down_m = (float(value) for value in half.split(","))
        return frame(sequence, STATION, COMMAND_INT,
                     struct.pack("<4fiifHBBBBB", half_north_m, half_east_m, half_down_m, float(distance_m),
                                 round(north_m * 1.0e4), round(east_m * 1.0e4), down_m, INSPECT, system,
                                 SUPERVISOR_COMPONENT, 1, 0, 0))
    if action.startswith("waypoint:"):
        _, index, count, point = action.split(":")
        north_m, east_m, down_m = (float(value) for value in point.split(","))
        return frame(sequence, STATION, COMMAND_INT,
                     struct.pack("<4fiifHBBBBB", float(index), float(count), 0.0, 0.0, round(north_m * 1.0e4),
                                 round(east_m * 1.0e4), down_m, PATROL_WAYPOINT, system, SUPERVISOR_COMPONENT, 1, 0,
                                 0))
    if action.startswith("laps:"):
        _, laps, period_s, count = action.split(":")
        return frame(sequence, STATION, COMMAND_LONG,
                     struct.pack("<7fHBBB", float(laps), float(period_s), float(count), 0.0, 0.0, 0.0, 0.0, PATROL,
                                 system, SUPERVISOR_COMPONENT, confirmation))
    if action.startswith("goal:"):
        north_m, east_m, down_m = (float(value) for value in action[5:].split(","))
        # MAV_FRAME_LOCAL_NED: x and y are metres times 10 000.
        return frame(sequence, STATION, COMMAND_INT,
                     struct.pack("<4fiifHBBBBB", 0.0, 0.0, 0.0, 0.0, round(north_m * 1.0e4),
                                 round(east_m * 1.0e4), down_m, REPOSITION, system, SUPERVISOR_COMPONENT, 1, 0, 0))
    return frame(sequence, STATION, COMMAND_LONG,
                 struct.pack("<7fHBBB", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, LONG_COMMANDS[action], system,
                             SUPERVISOR_COMPONENT, confirmation))


def heard(system: int, component: int, message_id: int, payload: bytes) -> tuple[str, str] | None:
    """What a message of the supervisor says, for the record."""
    if component != SUPERVISOR_COMPONENT:
        return None
    if message_id == COMMAND_ACK:
        acknowledged, result = struct.unpack_from("<HB", payload)
        return "ack", f"command={acknowledged} result={result}"
    if message_id == STATUSTEXT:
        return "text", payload[1:51].rstrip(b"\0").decode(errors="replace")
    if message_id == NAMED_VALUE_INT:
        value, = struct.unpack_from("<i", payload, 4)
        return payload[8:18].rstrip(b"\0").decode(errors="replace"), str(value)
    if message_id == HEARTBEAT:
        return "supervisor", f"system_status={payload[7]}"
    return None


class Station:
    """The station of one vehicle on the simulated autopilot's station link (PX4's UDP 18570 to 14550)."""

    def __init__(self, system: int = 1, port: int = 14550, autopilot: tuple[str, int] = ("127.0.0.1", 18570)):
        self.system = system
        self.autopilot = autopilot
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind(("0.0.0.0", port))
        self.socket.setblocking(False)
        self.on = False
        self.sequence = 0
        self.heartbeat_s: float | None = None
        # The command not yet acknowledged: its word, when it was last sent, how many times; the steps of the
        # operator's word still to send after it.
        self.unanswered: tuple[str, float, int] | None = None
        self.queued: list[str] = []
        self.said: dict[str, str] = {}

    def send(self, message: bytes) -> None:
        self.sequence += 1
        self.socket.sendto(message, self.autopilot)

    def say(self, action: str, now_s: float) -> None:
        self.queued = steps(action)
        self.say_next(now_s)

    def say_next(self, now_s: float) -> None:
        action = self.queued.pop(0)
        self.unanswered = (action, now_s, 1)
        self.send(command(self.sequence, self.system, action))

    def tick(self, now_s: float) -> list[tuple[str, str]]:
        """The heartbeat while the station is on, a command said again while it is not acknowledged
        (MAVLink's command protocol), and what the supervisor said since the last tick."""
        if self.on and (self.heartbeat_s is None or now_s - self.heartbeat_s >= 1.0):
            self.heartbeat_s = now_s
            self.send(heartbeat(self.sequence))
        news = []
        while True:
            try:
                datagram = self.socket.recv(4096)
            except BlockingIOError:
                break
            for system, component, message_id, payload in frames(datagram):
                said = heard(system, component, message_id, payload) if system == self.system else None
                if said is None:
                    continue
                if said[0] == "ack":
                    self.unanswered = None
                elif said[0] != "text":
                    # The periodic values are recorded when they change.
                    if self.said.get(said[0]) == said[1]:
                        continue
                    self.said[said[0]] = said[1]
                news.append(said)
        if self.unanswered is not None and now_s - self.unanswered[1] >= REPEAT_AFTER_S:
            action, _, attempts = self.unanswered
            if attempts >= ATTEMPTS:
                self.unanswered = None
                self.queued = []
                news.append(("unanswered", action))
            else:
                self.unanswered = (action, now_s, attempts + 1)
                self.send(command(self.sequence, self.system, action, confirmation=attempts))
        if self.unanswered is None and self.queued:
            self.say_next(now_s)
        return news
