#!/usr/bin/env python3
"""The RViz configurations of a recorded flight (roadmap item 20).

Written from the repository's debugging configurations, with the same
displays, and with what a recording needs changed:

- no panel and no dock, and a window half the screen wide: the 3D view is
  what is recorded, and drawn larger it costs the flight more;
- both views draw at half the debugging rate: two RViz instances beside a
  flight hold the simulator a seventh under its speed whatever they draw
  (r1013, r1016), and at 30 frames a second a little more;
- the top-down view follows the vehicle, looking straight down from a stated
  distance. The debugging view is fixed over a place of the map, which nobody
  at the desk turns during a recording; following, it keeps the flight in the
  middle of the picture in any location.

- the view from behind (a rendered recording's, in the place of the following
  view) looks at the vehicle from behind and turns with it, as the Gazebo
  window's camera does: it follows the frame `recording_follow`
  (recording_view_relay.py) from the direction that camera stands in, so that
  the recording's right half is the left half's picture drawn from what the
  vehicle knows. DISTANCE_M, from the view to the vehicle, is the recording's
  scale: RViz's lens is some 2.7 times narrower than the Gazebo window's, so
  at the Gazebo camera's own 7.8 m the vehicle is that much larger, and at
  21 m the two halves frame the same ground;
- the first-person view (a rendered recording's too) looks level along the
  vehicle's heading and draws what lies from the vehicle onward: what the
  vehicle knows as it lies before its camera. RViz's lens cannot be set and
  is a third as wide as the vehicle's camera, so the view stands behind the
  vehicle on its heading and draws nothing nearer than the vehicle. The
  vehicle's own marker is not drawn, the memory is drawn as its voxels, and
  the eye is a little over the vehicle's place, so that the plan's ribbons
  run ahead as a road does.

Usage: rviz_recording_view.py follow|top SOURCE.rviz OUTPUT.rviz
       rviz_recording_view.py behind SOURCE.rviz OUTPUT.rviz [DISTANCE_M]
       rviz_recording_view.py first-person SOURCE.rviz OUTPUT.rviz
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path

FOLLOW_FRAME = "drone_follow"
BEHIND_FRAME = "recording_follow"
# Where the Gazebo window's camera stands against the vehicle (render_flight_runtime.sh): behind and above.
BEHIND_BACK_M = 7.0
BEHIND_UP_M = 3.5
BEHIND_DISTANCE_M = 14.0
# RViz's lens cannot be set: the half of a recording is 40 degrees wide, where the vehicle's camera sees 120, and
# a view standing at the vehicle shows a fifth of the camera's picture, enlarged (the owner, 2026-12-19: "the
# zoom is very strong"). The first-person view therefore stands this far behind the vehicle on its heading and
# draws nothing nearer than the vehicle: the picture begins at the vehicle, as the camera's does, and 4 m ahead
# it is three quarters as wide as the camera's.
FIRST_PERSON_DISTANCE_M = 10.0
FIRST_PERSON_EYE_UP_M = 0.4
# The obstacle memory's displays and its voxel: seen from inside, the memory is drawn as the voxels it holds.
MEMORY_DISPLAYS = ("Accumulated 3D Obstacle Memory", "Observed Darkness Or Smoke")
MEMORY_VOXEL_M = 0.25
# RViz's third-person follower lifts its camera by this share of the distance (CAMERA_OFFSET of its XYOrbit
# base), which would leave the vehicle under the middle of the picture.
RVIZ_CAMERA_LIFT = 0.2
TOP_DISTANCE_M = 50
FRAME_RATE = 15
WINDOW = (
    "Window Geometry:\n  Height: 1080\n  Hide Left Dock: true\n"
    "  Hide Right Dock: true\n  Width: 960\n"
)


def follower_geometry(view: str, distance_m: float = BEHIND_DISTANCE_M) -> tuple[float, float, float, float]:
    """Of a view that turns with the followed frame: the distance to the point it looks at, its pitch, that
    point's height over the vehicle, and the distance nearer than which it draws nothing. From behind, the
    vehicle itself from the direction the Gazebo window's camera stands in; in the first person, level, on the
    vehicle's heading, from the vehicle's place onward."""
    if view == "first-person":
        return FIRST_PERSON_DISTANCE_M, 0.0, FIRST_PERSON_EYE_UP_M, FIRST_PERSON_DISTANCE_M
    return distance_m, math.atan2(BEHIND_UP_M, BEHIND_BACK_M), 0.0, 0.01


def follower_view(distance_m: float, pitch: float, up_m: float, near_m: float) -> str:
    """RViz's third-person follower behind the point `up_m` over the followed frame's origin, at the distance
    and the pitch, the point in the middle of the picture, nothing nearer than `near_m` drawn."""
    lift = RVIZ_CAMERA_LIFT * distance_m
    return (
        "      Class: rviz_default_plugins/ThirdPersonFollower\n"
        f"      Distance: {distance_m:.3f}\n"
        "      Focal Point:\n"
        f"        X: {-lift * math.sin(pitch):.3f}\n"
        "        Y: 0\n"
        f"        Z: {up_m - lift * math.cos(pitch):.3f}\n"
        "      Name: Recording\n"
        f"      Near Clip Distance: {near_m:g}\n"
        f"      Pitch: {pitch:.4f}\n"
        f"      Target Frame: {BEHIND_FRAME}\n"
        f"      Yaw: {math.pi:.4f}\n")


def recording_view(config: str, view: str, distance_m: float = BEHIND_DISTANCE_M) -> str:
    config, rates = re.subn(r"Frame Rate: \d+", f"Frame Rate: {FRAME_RATE}", config)
    if rates != 1:
        raise ValueError("the configuration states no frame rate")
    body = config[config.index("Visualization Manager:"):config.index("Window Geometry:")]
    config = "Panels: []\n" + body + WINDOW
    if view == "follow":
        return config
    head, current = config.split("    Current:\n", 1)
    current, tail = current.split("    Saved:", 1)
    if view in ("behind", "first-person"):
        if view == "first-person":
            # The vehicle's marker would stand in the view's own eye.
            head, drones = re.subn(r"Enabled: true\n(      Name: Drone\n)", r"Enabled: false\n\1", head)
            if drones != 1:
                raise ValueError("the configuration has no display of the vehicle's marker")
            # Points three pixels wide are a wall from afar and a sparse lattice from two metres.
            for name in MEMORY_DISPLAYS:
                head, clouds = re.subn(
                    rf"(      Name: {name}\n(?:      .*\n)*?      Size \(m\): )[\d.]+\n      Style: Points\n",
                    rf"\g<1>{MEMORY_VOXEL_M}\n      Style: Boxes\n", head)
                if clouds != 1:
                    raise ValueError(f"the configuration has no display {name}")
        return (head + "    Current:\n" + follower_view(*follower_geometry(view, distance_m))
                + "    Saved:" + tail)
    current = re.sub(r"Distance: [\d.]+", f"Distance: {TOP_DISTANCE_M}", current)
    current = re.sub(r"(X|Y|Z): [-\d.]+", r"\1: 0", current)
    current = re.sub(r"Target Frame: \S+", f"Target Frame: {FOLLOW_FRAME}", current)
    return head + "    Current:\n" + current + "    Saved:" + tail


if __name__ == "__main__":
    Path(sys.argv[3]).write_text(recording_view(
        Path(sys.argv[2]).read_text(), sys.argv[1],
        float(sys.argv[4]) if len(sys.argv) > 4 else BEHIND_DISTANCE_M))
