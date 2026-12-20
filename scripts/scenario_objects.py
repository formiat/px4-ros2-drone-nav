#!/usr/bin/env python3
"""Roadmap item 47: objects a scenario sets down in the running world, beside the flight.

An object is a box that stands still: textured (a plain surface is one the stereo matcher cannot match), with a
collision, so that the pair, the ring and the lidar see it as any wall and the vehicle's contact sensor reports a
touch as any contact (a crash, the owner's rule of 2026-09-29). It is what the inspection of an object flies
round where the world holds nothing that stands by itself (Urban: its truth is one connected volume).

    SCENARIO_OBJECTS="xmin,ymin,zmin,xmax,ymax,zmax;..."  (the world's frame, metres)

Each box is created in the running world where the variable puts it; the world's file is not changed, and neither
are its truth grids (the object's truth is its geometry: tools/truth_with_box.py writes it into a copy for the
measures). This is an evaluation component nobody tells the vehicle about: no production node reads the
variable or the objects' names (the contract test holds them here), and the mission is given its object by the
operator's command, as a box in the map frame. The objects' places as the world then reports them go to the
run's directory, for the check after the flight.
"""

from __future__ import annotations

import argparse
import csv
import sys
import time
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from moving_bodies import texture_png  # noqa: E402


@dataclass(frozen=True)
class Box:
    """A box by its low and high corners."""

    low: tuple[float, float, float]
    high: tuple[float, float, float]

    @property
    def centre(self) -> tuple[float, float, float]:
        return tuple(0.5 * (a + b) for a, b in zip(self.low, self.high))

    @property
    def size(self) -> tuple[float, float, float]:
        return tuple(b - a for a, b in zip(self.low, self.high))


def parse_boxes(text: str) -> list[Box]:
    """The boxes of SCENARIO_OBJECTS."""
    boxes = []
    for item in filter(None, (part.strip() for part in text.split(";"))):
        values = [float(value) for value in item.split(",")]
        if len(values) != 6:
            raise ValueError(f"an object is xmin,ymin,zmin,xmax,ymax,zmax: {item!r}")
        box = Box(tuple(values[:3]), tuple(values[3:]))
        if min(box.size) <= 0.0:
            raise ValueError(f"an object's high corner lies over its low one: {item!r}")
        boxes.append(box)
    return boxes


def object_name(index: int) -> str:
    return f"scenario_object_{index}"


def object_sdf(index: int, box: Box, texture: Path) -> str:
    """The object's model: static, with a collision, its texture on every face."""
    x, y, z = box.centre
    geometry = "<box><size>{} {} {}</size></box>".format(*box.size)
    return f"""<?xml version="1.0"?>
<sdf version="1.10"><model name="{object_name(index)}"><static>true</static>
<pose>{x} {y} {z} 0 0 0</pose>
<link name="link">
  <collision name="body"><geometry>{geometry}</geometry></collision>
  <visual name="body"><geometry>{geometry}</geometry>
    <material><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>{texture}</albedo_map></metal></pbr></material>
  </visual></link></model></sdf>"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--world", required=True)
    parser.add_argument("--objects", required=True)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    boxes = parse_boxes(args.objects)
    if not boxes:
        return 0

    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    node = Node()
    texture = args.output.with_suffix(".texture.png").resolve()
    texture_png(texture, args.seed)
    # The create service answers once the world runs: tried for a minute.
    for index, box in enumerate(boxes):
        factory = EntityFactory()
        factory.sdf = object_sdf(index, box, texture)
        factory.name = object_name(index)
        factory.allow_renaming = False
        for _ in range(12):
            ok, reply = node.request(f"/world/{args.world}/create", factory, EntityFactory, Boolean, 5000)
            if ok and reply.data:
                break
            time.sleep(1.0)
        else:
            raise RuntimeError(f"the object {index} could not be created in the world")

    # Where the world reports each object: read once every object has been seen, for half a minute at most.
    placed: dict[int, tuple[float, float, float]] = {}

    def on_poses(message: Pose_V) -> None:
        for pose in message.pose:
            if pose.name.startswith("scenario_object_"):
                placed[int(pose.name.rsplit("_", 1)[1])] = (pose.position.x, pose.position.y, pose.position.z)

    node.subscribe(Pose_V, f"/world/{args.world}/pose/info", on_poses)
    deadline = time.monotonic() + 30.0
    while len(placed) < len(boxes) and time.monotonic() < deadline:
        time.sleep(0.2)
    with args.output.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["index", "xmin", "ymin", "zmin", "xmax", "ymax", "zmax", "x", "y", "z"])
        for index, box in enumerate(boxes):
            where = placed.get(index, (float("nan"),) * 3)
            writer.writerow([index, *box.low, *box.high, *(f"{value:.4f}" for value in where)])
            print(f"SCENARIO_OBJECT index={index} box=({box.low[0]:.3f},{box.low[1]:.3f},{box.low[2]:.3f}).."
                  f"({box.high[0]:.3f},{box.high[1]:.3f},{box.high[2]:.3f}) "
                  f"pose=({where[0]:.3f},{where[1]:.3f},{where[2]:.3f})", flush=True)
    return 0 if len(placed) == len(boxes) else 1


if __name__ == "__main__":
    sys.exit(main())
