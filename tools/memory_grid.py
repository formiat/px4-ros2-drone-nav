#!/usr/bin/env python3
"""memory_grid.py BAG T OUT: the obstacle memory a stack's bag holds at the simulation time T, as the grid the planner
probe reads (`drone_city_nav/tools/persistent_planner_probe.cpp`): the last raw snapshot before T with the chunks of
the deltas after it. The bag is a flight's or a replay's that recorded the memory
(`tools/replay_stack.sh DIR RATE /drone_city_nav/raw_obstacle_snapshot_3d /drone_city_nav/raw_obstacle_delta_3d`).
Host, with the mcap library and its ROS 2 decoder (`$DRONE_GAZEBO_HEAVY_DATA_DIR/tools/bagpy/bin/python -I`)."""
import sys

from mcap.reader import NonSeekingReader
from mcap_ros2.decoder import DecoderFactory

SNAPSHOT = "/drone_city_nav/raw_obstacle_snapshot_3d"
DELTA = "/drone_city_nav/raw_obstacle_delta_3d"


def main() -> int:
    if len(sys.argv) != 4:
        print(__doc__)
        return 2
    bag, time_s, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
    chunks, head, snapshot_s, deltas, revision = {}, None, None, 0, 0
    with open(bag, "rb") as stream:
        # Read as a stream, in the order of record: a bag of a replay stopped before its end has no summary to seek by.
        reader = NonSeekingReader(stream, decoder_factories=[DecoderFactory()])
        for _, channel, _, message in reader.iter_decoded_messages(topics=[SNAPSHOT, DELTA], log_time_order=False):
            stamp_s = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            if stamp_s > time_s:
                break
            if channel.topic == SNAPSHOT:
                chunks, snapshot_s, deltas = {}, stamp_s, 0
            elif snapshot_s is None:
                continue
            else:
                deltas += 1
            revision = message.obstacle_snapshot_revision
            head = (message.origin_x_m, message.origin_y_m, message.origin_z_m, message.resolution_m,
                    message.width_cells, message.height_cells, message.depth_cells, message.chunk_size_cells)
            for chunk in message.chunks:
                chunks[(chunk.x, chunk.y, chunk.z)] = (list(chunk.observed_words), list(chunk.occupied_words))
    if head is None:
        print(f"no snapshot before {time_s} in {bag}")
        return 1
    with open(out, "w") as grid:
        grid.write(" ".join(str(value) for value in head) + f" {len(chunks)}\n")
        for (x, y, z), (observed, occupied) in chunks.items():
            grid.write(f"{x} {y} {z} " + " ".join(f"{word:x}" for word in observed) + " "
                       + " ".join(f"{word:x}" for word in occupied) + "\n")
    print(f"snapshot at {snapshot_s:.1f} s, {deltas} deltas to {time_s}, revision {revision}, {len(chunks)} chunks -> {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
