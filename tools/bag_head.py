#!/usr/bin/env python3
"""bag_head.py IN.mcap OUT.mcap SECONDS: the first SECONDS of a stack's bag written as a closed bag, read as a stream,
so a bag whose recorder was killed (no summary, no metadata.yaml) reads too; `ros2 bag reindex -s mcap DIR` in the
container then gives the directory of OUT its metadata, and tools/replay_stack.sh plays it. Logs its start, every
200 000 messages and its end. Host, with the mcap library (`$DRONE_GAZEBO_HEAVY_DATA_DIR/tools/bagpy/bin/python -I`)."""
import sys
import time

from mcap.reader import NonSeekingReader
from mcap.writer import Writer

src, dst, span_s = sys.argv[1], sys.argv[2], float(sys.argv[3])
began = time.time()
print(f"bag_head start {time.strftime('%T')} span {span_s} s", flush=True)
with open(src, "rb") as stream, open(dst, "wb") as out:
    writer = Writer(out)
    writer.start(profile="ros2", library="bag_head")
    schemas, channels, first, count = {}, {}, None, 0
    for schema, channel, message in NonSeekingReader(stream).iter_messages(log_time_order=False):
        if first is None:
            first = message.log_time
        if message.log_time - first > span_s * 1e9:
            break
        if schema.id not in schemas:
            schemas[schema.id] = writer.register_schema(schema.name, schema.encoding, schema.data)
        if channel.id not in channels:
            channels[channel.id] = writer.register_channel(channel.topic, channel.message_encoding, schemas[schema.id], channel.metadata)
        writer.add_message(channels[channel.id], message.log_time, message.data, message.publish_time, message.sequence)
        count += 1
        if count % 200000 == 0:
            print(f"  {count} messages, {(message.log_time - first) / 1e9:.0f} of {span_s:.0f} s, {time.time() - began:.0f} s", flush=True)
    writer.finish()
print(f"bag_head done {count} messages in {time.time() - began:.0f} s", flush=True)
