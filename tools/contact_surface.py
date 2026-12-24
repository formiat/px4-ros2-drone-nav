#!/usr/bin/env python3
"""contact_surface.py [--reach=M] RUN...: the surface a flight's contact was made with, read from the world's own
collision mesh (the register's row of a landing read as a crash).

The crash node (`collision_crash_node`) takes a contact for a landing only when every normal the physics gives is
within 25 degrees of the vertical, and its line does not print the normals. For each `VEHICLE_DESTROYED` line of
a run (log/runs/RUN/ros_drone_nav.log: the obstacle's collision and the contact point in the world's frame) the
tool finds the collision's model in the world the run flew (the manifest's `world.path`), reads its mesh (a
Collada file, its unit applied; the model's pose has to be a translation) and prints the triangles within the
reach of the contact point (0.5 m unless given), each with its extent, its normal and its height at the point,
and how far the point lies from the nearest edge of a triangle under it. A level floor whose seam the point lies
on is a landing the rule refused; a wall, a step or a slope under the point is not.
"""
import argparse
import json
import re
from pathlib import Path

import numpy as np

DESTROYED = re.compile(
    r"VEHICLE_DESTROYED role=\d+ [^\n]*?obstacle_collision='([^':]+)::[^']*' contact=\(([-\d.]+), ([-\d.]+), ([-\d.]+)\)"
    r" altitude=([-\d.]+) speed=([-\d.]+) attitude_rpy=\(([-\d.]+), ([-\d.]+),")


def triangles(mesh_path):
    """The mesh's triangles in metres, an array (N, 3, 3)."""
    text = mesh_path.read_text()
    unit = re.search(r"<unit[^>]*meter=\"([-\d.eE]+)\"", text)
    scale = float(unit.group(1)) if unit else 1.0
    found = []
    for geometry in re.findall(r"<geometry[^>]*>(.*?)</geometry>", text, flags=re.S):
        arrays = {match.group(1): np.array(match.group(2).split(), dtype=float)
                  for match in re.finditer(r"<float_array id=\"([^\"]+)\"[^>]*>([^<]*)</float_array>", geometry)}
        source = re.search(r"<vertices[^>]*>\s*<input semantic=\"POSITION\" source=\"#([^\"]+)\"", geometry).group(1)
        points = next(values for name, values in arrays.items() if name.startswith(source)).reshape(-1, 3) * scale
        for primitive in re.finditer(r"<(triangles|polylist)[^>]*>(.*?)</\1>", geometry, flags=re.S):
            body = primitive.group(2)
            inputs = max(int(offset) for offset in re.findall(r"offset=\"(\d+)\"", body)) + 1
            vertex = (re.search(r"semantic=\"VERTEX\"[^>]*offset=\"(\d+)\"", body)
                      or re.search(r"offset=\"(\d+)\"[^>]*semantic=\"VERTEX\"", body))
            index = np.array(re.search(r"<p>([^<]*)</p>", body).group(1).split(), dtype=int)
            found.append(points[index.reshape(-1, inputs)[:, int(vertex.group(1))].reshape(-1, 3)])
    return np.concatenate(found)


def edge_distance(point, triangle):
    """The level distance from the point to the nearest edge of the triangle."""
    least = float("inf")
    for first, second in ((0, 1), (1, 2), (2, 0)):
        start, along = triangle[first][:2], triangle[second][:2] - triangle[first][:2]
        share = np.clip(np.dot(point[:2] - start, along) / max(np.dot(along, along), 1.0e-12), 0.0, 1.0)
        least = min(least, float(np.linalg.norm(point[:2] - start - share * along)))
    return least


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--reach", type=float, default=0.5, help="how far round the contact point to read, m")
    parser.add_argument("runs", nargs="+")
    arguments = parser.parse_args()
    for run in arguments.runs:
        directory = Path("log/runs") / run
        log = (directory / "ros_drone_nav.log").read_text(errors="replace")
        events = DESTROYED.findall(log)
        if not events:
            print(f"{run}: no VEHICLE_DESTROYED line")
            continue
        world = Path(json.loads((directory / "manifest.json").read_text())["world"]["path"])
        text = world.read_text()
        for name, x, y, z, altitude, speed, roll, pitch in events[:1]:
            model = re.search(rf"<model name=\"{re.escape(name)}\">(.*?)</model>", text, flags=re.S)
            if model is None:
                print(f"{run}: the world holds no model {name}")
                continue
            pose = [float(value) for value in re.search(r"<pose>([^<]+)</pose>", model.group(1)).group(1).split()]
            uri = re.search(r"<collision[^>]*>.*?<uri>([^<]+)</uri>", model.group(1), flags=re.S)
            print(f"{run}: the contact with {name} at ({x}, {y}, {z}) in the world's frame, speed {speed} m/s, "
                  f"roll {roll} pitch {pitch} rad")
            if uri is None or any(abs(angle) > 1.0e-9 for angle in pose[3:]):
                print("  the collision is no mesh, or its model is turned: not read")
                continue
            point = np.array([float(x), float(y), float(z)]) - np.array(pose[:3])
            mesh = triangles(world.parent / uri.group(1))
            low, high = mesh.min(axis=1), mesh.max(axis=1)
            near = np.all((low <= point + arguments.reach) & (high >= point - arguments.reach), axis=1)
            print(f"  in the model's frame ({point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f}); the mesh "
                  f"{world.parent.name}/{uri.group(1)}: {len(mesh)} triangles, {int(near.sum())} within "
                  f"{arguments.reach:.2f} m of the point")
            for triangle in mesh[near]:
                normal = np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0])
                normal /= max(np.linalg.norm(normal), 1.0e-12)
                tilt = np.degrees(np.arccos(min(abs(normal[2]), 1.0)))
                height = (triangle[0][2] - (normal[0] * (point[0] - triangle[0][0])
                                            + normal[1] * (point[1] - triangle[0][1])) / normal[2]
                          if abs(normal[2]) > 1.0e-6 else float("nan"))
                print(f"    x {triangle[:, 0].min():.2f} to {triangle[:, 0].max():.2f}, y {triangle[:, 1].min():.2f} "
                      f"to {triangle[:, 1].max():.2f}, z {triangle[:, 2].min():.3f} to {triangle[:, 2].max():.3f}; "
                      f"{tilt:.1f} degrees off the level; its height at the point {height:.3f} m "
                      f"(the point {point[2] - height:+.3f} m over it); the nearest edge {edge_distance(point, triangle):.3f} m "
                      f"from the point")


if __name__ == "__main__":
    main()
