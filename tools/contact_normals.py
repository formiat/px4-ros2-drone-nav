#!/usr/bin/env python3
"""contact_normals.py FILE...: the normals of the contact system's messages (`gz topic -e` text, as
tools/contact_drop.sh writes them), against the crash judge's rule (specification A9).

For each file: the messages, the normals in them, and how many stand more than 25 degrees off the vertical; the
first twelve of those with the vehicle's collision, the normal, the place, the depth and how far the point stands
over the lowest point of its pair with a vertical normal (a seam of a level floor's mesh stands at the floor's
height, some millimetres; a wall beside a skid over the skid's 15 mm).
"""
import math
import re
import sys


def vectors(tag, text):
    found = []
    for block in re.findall(tag + r" \{(.*?)\}", text, flags=re.S):
        found.append(tuple(float(match.group(1)) if (match := re.search(rf"\b{axis}: ([-\d.e]+)", block)) else 0.0
                           for axis in "xyz"))
    return found


def vertical(normal):
    return abs(normal[2]) >= 0.9 * math.sqrt(sum(value * value for value in normal))


def main():
    for path in sys.argv[1:]:
        messages = open(path).read().split("header {")[1:]
        total = off = 0
        first = None
        for index, message in enumerate(messages):
            for contact in message.split("\ncontact {")[1:]:
                pair = re.findall(r'name: "([^"]+)"', contact)
                normals, places = vectors("normal", contact), vectors("position", contact)
                depths = [float(value) for value in re.findall(r"depth: ([-\d.e]+)", contact)]
                held = [place[2] for normal, place in zip(normals, places) if vertical(normal)]
                total += len(normals)
                for normal, place, depth in zip(normals, places, depths):
                    if vertical(normal):
                        continue
                    off += 1
                    first = index if first is None else first
                    if off <= 12:
                        over = f"{(place[2] - min(held)) * 1000.0:+.1f} mm over the pair's lowest held point" if held \
                            else "no vertical normal in the pair"
                        print(f"  message {index}, {pair[0].split('::')[-1]}: normal ({normal[0]:+.3f}, {normal[1]:+.3f}, "
                              f"{normal[2]:+.3f}) at ({place[0]:.3f}, {place[1]:.3f}, {place[2]:.4f}), depth "
                              f"{depth * 1000.0:.2f} mm, {over}; the pair's normals {len(normals)}")
        print(f"{path}: {len(messages)} messages, {total} normals, {off} more than 25 degrees off the vertical"
              + (f", the first in message {first}" if first is not None else ""))


if __name__ == "__main__":
    main()
