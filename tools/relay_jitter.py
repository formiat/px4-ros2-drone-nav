#!/usr/bin/env python3
"""relay_jitter.py OUT_DIR LABEL [--set default|faults] [--rate R] [--bag DIR] [--imu CMD] [--gnss CMD] [--camera CMD]:
what the simulator's three fault relays add to the streams they stand in (roadmap items 52 and 56: the results a
rewrite is read against). One run plays one recorded input through the three relays at once, as a flight does:

- the autopilot's IMU samples and satellite fixes of a kept stack bag (default the lost-signal flight r4867:
  `/fmu/out/sensor_combined` at 250 Hz as flown, `--rate 4` for 1000 Hz; the fixes are the bag's relayed
  `/drone_city_nav/simulation/gnss` played as `/fmu/out/vehicle_gps_position`, the autopilot's own topic not being
  in a stack bag), played by `ros2 bag play` and recorded, input and output, by `ros2 bag record`: a bag keeps
  the moment each message was published (the middleware's source timestamp), so a relay's delay is its output's
  publication minus its input's, with no listener of the tool's own in between;
- the stereo pair's frames on Gazebo Transport, which keeps no such moment: frames of the flown size (1280 by
  960 RGB, 7.5 Hz a side) published and received by this tool, the delay from its `publish` to its callback on
  the relayed topic (the tool's own serialization and reception are in the figure, alike for every relay).

Each relay's share of a core and resident memory are read from /proc once a second. `--set default` is what
every flight of the default profile runs (IMU `jitter`, frames moved by 2 ms, the honest signal); `--set faults`
the scheduled failures (IMU `holes`, frames `moderate`, the signal `lost@30:90`). The commands default to what
the runtime starts (scripts/runtime_evidence_runtime.sh); the tool appends each relay's own arguments.

Host: runs itself in the dev container (`--inner`), then reads the run with the mcap library
(`$DRONE_GAZEBO_HEAVY_DATA_DIR/tools/bagpy/bin/python -I tools/relay_jitter.py ...`, the environment of tools/view_flight.sh
--install). `relay_jitter.py --table OUT_DIR LABEL...` prints the rows of runs already made;
`--verdict OUT_DIR OLD_A OLD_B NEW...` reads new runs against the old code's two (roadmap item 56: no worse than
the worse of the two plus the difference between them). Nothing else may run beside a run: it is a timing
measurement.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[1]
DEFAULT_BAG = "log/tools/efs/stage4/fourteenth/bag/r4867"
SETS = {
    "default": {"imu": "jitter", "camera": "none", "camera_offset_ms": 2, "gnss": ""},
    "faults": {"imu": "holes", "camera": "moderate", "camera_offset_ms": 0, "gnss": "lost@30:90"},
}
COMMANDS = {
    "imu": "install/drone_fault_relays/lib/drone_fault_relays/imu_stream_faults",
    "gnss": "install/drone_fault_relays/lib/drone_fault_relays/gnss_fault_relay",
    "camera": "install/drone_fault_relays/lib/drone_fault_relays/camera_stream_faults",
}
IMU_IN = "/fmu/out/sensor_combined"
IMU_OUT = IMU_IN + "/relayed"
GNSS_IN = "/fmu/out/vehicle_gps_position"
GNSS_OUT = "/drone_city_nav/simulation/gnss"
LANDED = "/fmu/out/vehicle_land_detected"
SEED = 1
WORLD, MODEL = "relay_jitter", "vehicle"
FRAME_HZ, FRAME_WIDTH, FRAME_HEIGHT = 7.5, 1280, 960


def camera_topic(side: str) -> str:
    return f"/world/{WORLD}/model/{MODEL}/link/stereo_tof_link/sensor/stereo_{side}/image"


def frame_stamp_ns(data: bytes) -> int:
    """The stamp at the head of a serialized gz.msgs.Image: field 1 its header, whose field 1 is the time."""
    def varint(position: int) -> tuple[int, int]:
        value = shift = 0
        while True:
            byte = data[position]
            position += 1
            value |= (byte & 0x7F) << shift
            if not byte & 0x80:
                return value, position
            shift += 7
    position = 1 if data[:1] == b"\x0a" else len(data)
    seconds = nanoseconds = 0
    if position < len(data):
        _, position = varint(position)
        if data[position:position + 1] == b"\x0a":
            length, position = varint(position + 1)
            end = position + length
            while position < end:
                key, position = varint(position)
                value, position = varint(position)
                if key == 0x08:
                    seconds = value
                elif key == 0x10:
                    nanoseconds = value
    return seconds * 1_000_000_000 + nanoseconds


def run_inner(out: Path, bag: str, chosen: dict, rate: float, commands: dict[str, str]) -> int:
    """Inside the container: the relays, the recorder, the player and the frames, then the samples of /proc."""
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node, SubscribeOptions

    out.mkdir(parents=True, exist_ok=True)
    environment = dict(os.environ, ROS_DOMAIN_ID="77", GZ_PARTITION="relay_jitter", PYTHONUNBUFFERED="1")
    os.environ["GZ_PARTITION"] = "relay_jitter"
    relay_arguments = {
        "imu": ["--profile", chosen["imu"], "--seed", str(SEED), "--output", str(out / "imu_stream.csv")],
        "gnss": ["--faults", chosen["gnss"], "--seed", str(SEED), "--output", str(out / "gnss_relay.csv")],
        "camera": ["--world", WORLD, "--model", MODEL, "--profile", chosen["camera"], "--seed", str(SEED),
                   "--stamp-offset-ms", str(chosen["camera_offset_ms"]), "--output", str(out / "camera_stream.csv")],
    }
    relays = {}
    for name, arguments in relay_arguments.items():
        log = (out / f"{name}.log").open("w")
        relays[name] = subprocess.Popen(commands[name].split() + arguments, stdout=log, stderr=subprocess.STDOUT,
                                        env=environment, cwd=REPOSITORY)
    qos = out / "qos.yaml"
    qos.write_text("".join(f"{topic}:\n  reliability: best_effort\n  durability: volatile\n  history: keep_last\n"
                           f"  depth: 5000\n" for topic in (IMU_IN, IMU_OUT, GNSS_IN, GNSS_OUT, LANDED)))
    time.sleep(4.0)
    subprocess.run(["rm", "-rf", str(out / "bag")], check=True)
    recorder = subprocess.Popen(
        ["ros2", "bag", "record", "-s", "mcap", "-o", str(out / "bag"), "--qos-profile-overrides-path", str(qos),
         "--topics", IMU_IN, IMU_OUT, GNSS_IN, GNSS_OUT, LANDED],
        stdout=(out / "record.log").open("w"), stderr=subprocess.STDOUT, env=environment, start_new_session=True)
    time.sleep(5.0)
    player = subprocess.Popen(
        ["ros2", "bag", "play", bag, "--rate", str(rate), "--topics", IMU_IN, GNSS_OUT, LANDED,
         "--remap", f"{GNSS_OUT}:={GNSS_IN}"],
        stdout=(out / "play.log").open("w"), stderr=subprocess.STDOUT, env=environment)

    node = Node()
    sent: dict[tuple[str, int], int] = {}
    received: list[tuple[str, int, int]] = []
    lock = threading.Lock()
    publishers = {}
    for side in ("left", "right"):
        publishers[side] = node.advertise(camera_topic(side), Image)

        def on_frame(data: bytes, _info, side=side) -> None:
            now = time.monotonic_ns()
            with lock:
                received.append((side, frame_stamp_ns(data), now))

        if not node.subscribe_raw(camera_topic(side) + "/relayed", on_frame, "gz.msgs.Image", SubscribeOptions()):
            print(f"cannot subscribe to {camera_topic(side)}/relayed", file=sys.stderr)
            return 1
    frame = Image()
    frame.width, frame.height, frame.step = FRAME_WIDTH, FRAME_HEIGHT, FRAME_WIDTH * 3
    frame.pixel_format_type = 3  # RGB_INT8
    frame.data = bytes(FRAME_WIDTH * FRAME_HEIGHT * 3)

    ticks = os.sysconf("SC_CLK_TCK")
    page = os.sysconf("SC_PAGE_SIZE")

    def usage(pid: int) -> tuple[float, float]:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        return (int(fields[11]) + int(fields[12])) / ticks, int(fields[21]) * page / 1.0e6

    samples = []
    previous = {name: usage(process.pid) for name, process in relays.items()}
    started = time.monotonic()
    next_sample = started + 1.0
    index = 0
    print(f"relay_jitter start {time.strftime('%F %T')} rate {rate} set {json.dumps(chosen)}", flush=True)
    while player.poll() is None:
        # The frames' stamps advance as the simulation clock would at this rate, from ten seconds on.
        due = started + index / (FRAME_HZ * rate)
        if time.monotonic() >= due:
            stamp_ns = 10_000_000_000 + int(round(index * 1.0e9 / FRAME_HZ))
            frame.header.stamp.sec, frame.header.stamp.nsec = divmod(stamp_ns, 1_000_000_000)
            for side in ("left", "right"):
                with lock:
                    sent[(side, stamp_ns)] = time.monotonic_ns()
                publishers[side].publish(frame)
            index += 1
        if time.monotonic() >= next_sample:
            for name, process in relays.items():
                cpu_s, rss_mb = usage(process.pid)
                samples.append([f"{next_sample - started:.0f}", name, f"{cpu_s - previous[name][0]:.4f}", f"{rss_mb:.1f}"])
                previous[name] = (cpu_s, rss_mb)
            if int(next_sample - started) % 30 == 0:
                print(f"relay_jitter {next_sample - started:.0f} s played, {index} frames a side sent, "
                      f"{len(received)} received", flush=True)
            next_sample += 1.0
        time.sleep(0.001)
    time.sleep(3.0)
    os.killpg(recorder.pid, signal.SIGINT)
    recorder.wait(timeout=30)
    for process in relays.values():
        process.send_signal(signal.SIGINT)
    for process in relays.values():
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.terminate()
    with (out / "proc.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["t_s", "relay", "cpu_s", "rss_mb"])
        writer.writerows(samples)
    with (out / "frames.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["side", "stamp_ns", "sent_ns", "received_ns"])
        offset_ns = int(chosen["camera_offset_ms"]) * 1_000_000
        arrived = {(side, stamp_ns - offset_ns): at for side, stamp_ns, at in received}
        for (side, stamp_ns), at in sorted(sent.items(), key=lambda item: item[1]):
            writer.writerow([side, stamp_ns, at, arrived.get((side, stamp_ns), "")])
    (out / "run.json").write_text(json.dumps({"set": chosen, "rate": rate, "bag": bag, "commands": commands,
                                              "elapsed_s": time.monotonic() - started}))
    print(f"relay_jitter end {time.strftime('%F %T')} frames a side {index}", flush=True)
    return 0


def percentiles(values: list[float]) -> str:
    if not values:
        return "no messages"
    ordered = sorted(values)

    def at(share: float) -> float:
        return ordered[min(len(ordered) - 1, int(share * len(ordered)))]
    return f"{at(0.50):.3f} / {at(0.95):.3f} / {at(0.99):.3f} / {ordered[-1]:.3f}"


def windows(path: Path) -> list[tuple[float, float]]:
    with path.open() as stream:
        return [(float(row["start_s"]), float(row["start_s"]) + float(row["length_s"])) for row in csv.DictReader(stream)]


def rows_of(out: Path) -> list[list[str]]:
    """The table's rows of one run: per relay, the delay it adds, what it lost or reordered, its core and memory."""
    from mcap.reader import make_reader

    run = json.loads((out / "run.json").read_text())
    chosen = run["set"]
    streams: dict[str, list[tuple[int, bytes]]] = {topic: [] for topic in (IMU_IN, IMU_OUT, GNSS_IN, GNSS_OUT, LANDED)}
    for path in sorted((out / "bag").glob("*.mcap")):
        with path.open("rb") as stream:
            for _, channel, message in make_reader(stream).iter_messages(topics=list(streams)):
                streams[channel.topic].append((message.publish_time, bytes(message.data)))
    usage: dict[str, list[tuple[float, float]]] = {"imu": [], "gnss": [], "camera": []}
    with (out / "proc.csv").open() as stream:
        for row in csv.DictReader(stream):
            usage[row["relay"]].append((float(row["cpu_s"]), float(row["rss_mb"])))

    def stamp_us(data: bytes) -> int:
        return int.from_bytes(data[4:12], "little")

    def reordered(order: list[int]) -> int:
        return sum(1 for before, after in zip(order, order[1:]) if after < before)

    def unaccounted(inputs: list[tuple[int, bytes]], relayed: set[int], dropped) -> int:
        """Inputs neither relayed nor dropped by the schedule, the first second left out: the player's first
        messages reach the recorder and the relay as each discovers it."""
        first_ns = inputs[0][0] + 1_000_000_000 if inputs else 0
        return sum(1 for index, (published, data) in enumerate(inputs)
                   if published >= first_ns and index not in relayed and not dropped(data))

    results = {}
    # The IMU relay: a sample is known by its bytes after the stamp (the jitter profile rewrites the stamp).
    holes = windows(out / "imu_stream.schedule.csv")
    by_payload: dict[bytes, list[int]] = {}
    for index, (_, data) in enumerate(streams[IMU_IN]):
        by_payload.setdefault(data[12:], []).append(index)
    delays, order = [], []
    for published, data in streams[IMU_OUT]:
        candidates = by_payload.get(data[12:])
        if candidates:
            index = candidates.pop(0)
            order.append(index)
            delays.append((published - streams[IMU_IN][index][0]) * 1.0e-6)
    # What the relay dropped by its schedule: the jitter profile's log names every sample (the schedule file
    # rounds its gaps to a millisecond), the two holes are whole seconds.
    with (out / "imu_stream.csv").open() as stream:
        logged = {round(float(row["stamp_s"]) * 1000.0) for row in csv.DictReader(stream) if row["action"] == "dropped"}

    def imu_dropped(data: bytes) -> bool:
        if chosen["imu"] == "jitter":
            return stamp_us(data) // 1000 in logged
        return any(start <= stamp_us(data) * 1.0e-6 < end for start, end in holes)
    results["imu"] = (chosen["imu"], len(streams[IMU_IN]), delays, unaccounted(streams[IMU_IN], set(order), imu_dropped),
                      reordered(order))
    # The satellite relay keeps the fix's stamp; a `lost` fault counts from the first sample not landed.
    airborne_us = next((stamp_us(data) for _, data in streams[LANDED] if data[15] == 0), None)
    lost = []
    for item in [part for part in chosen["gnss"].split(";") if part.strip()]:
        start, duration = item.split("@", 1)[1].split(":")[:2]
        lost.append((float(start), float(start) + float(duration)))
    by_stamp = {stamp_us(data): index for index, (_, data) in enumerate(streams[GNSS_IN])}
    delays, order = [], []
    for published, data in streams[GNSS_OUT]:
        index = by_stamp.get(stamp_us(data))
        if index is not None:
            order.append(index)
            delays.append((published - streams[GNSS_IN][index][0]) * 1.0e-6)

    def gnss_dropped(data: bytes) -> bool:
        return airborne_us is not None and any(
            start <= (stamp_us(data) - airborne_us) * 1.0e-6 < end for start, end in lost)
    results["gnss"] = (chosen["gnss"] or "honest", len(streams[GNSS_IN]), delays,
                       unaccounted(streams[GNSS_IN], set(order), gnss_dropped), reordered(order))
    # The frames: those inside a scheduled fault are dropped or held by design and are left out of the delay.
    faults = windows(out / "camera_stream.schedule.csv")
    delays, missing, total, order = [], 0, 0, []
    with (out / "frames.csv").open() as stream:
        for row in csv.DictReader(stream):
            stamp_s = int(row["stamp_ns"]) * 1.0e-9
            if any(start <= stamp_s < end for start, end in faults):
                continue
            total += 1
            if row["received_ns"]:
                delays.append((int(row["received_ns"]) - int(row["sent_ns"])) * 1.0e-6)
                order.append(int(row["received_ns"]))
            else:
                missing += 1
    results["camera"] = (f"{chosen['camera']}, {chosen['camera_offset_ms']} ms", total, delays, missing,
                         reordered(order))
    rows = []
    for name, (profile, inputs, delays, missing, inversions) in results.items():
        cpu = [share for share, _ in usage[name]]
        rss = [megabytes for _, megabytes in usage[name]]
        rows.append([out.name, name, profile, f"{run['rate']:g}", str(inputs), percentiles(delays), str(missing),
                     str(inversions), f"{100.0 * sum(cpu) / max(len(cpu), 1):.1f} / {100.0 * max(cpu, default=0.0):.1f}",
                     f"{max(rss, default=0.0):.0f}"])
    return rows


def verdict_rows(out: Path, old: list[str], new: list[str]) -> list[list[str]]:
    """Roadmap item 56's "no worse": a new run's figure is at most the worse of the old code's two runs plus the
    difference between them (the delay's percentiles, the mean share of a core, the memory); the messages lost and
    reordered are no more than the old code's."""

    def figures(label: str) -> dict[str, dict[str, float]]:
        table = {}
        for row in rows_of(out / label):
            delay = [float(cell) for cell in row[5].split(" / ")]
            table[row[1]] = {"delay p50, ms": delay[0], "delay p95, ms": delay[1], "delay p99, ms": delay[2],
                             "core mean, %": float(row[8].split(" / ")[0]), "RSS, MB": float(row[9]),
                             "lost": float(row[6]), "reordered": float(row[7])}
        return table

    first, second = figures(old[0]), figures(old[1])
    runs = [figures(label) for label in new]
    rows = []
    for relay, quantities in first.items():
        for quantity, a in quantities.items():
            b = second[relay][quantity]
            bound = max(a, b) + (0.0 if quantity in ("lost", "reordered") else abs(a - b))
            values = [run[relay][quantity] for run in runs]
            rows.append([relay, quantity, f"{a:g}", f"{b:g}", f"{bound:g}", *(f"{value:g}" for value in values),
                         "no worse" if all(value <= bound for value in values) else "WORSE"])
    return rows


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out_dir", type=Path)
    parser.add_argument("labels", nargs="+")
    parser.add_argument("--table", action="store_true", help="only print the rows of runs already made")
    parser.add_argument("--verdict", action="store_true",
                        help="LABEL... is OLD_A OLD_B NEW...: each new run against the old code's two")
    parser.add_argument("--inner", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--set", choices=sorted(SETS), default="default")
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--bag", default=DEFAULT_BAG)
    for name, command in COMMANDS.items():
        parser.add_argument(f"--{name}", default=command)
    args = parser.parse_args()
    commands = {name: getattr(args, name) for name in COMMANDS}
    if args.inner:
        return run_inner(args.out_dir / args.labels[0], f"{args.bag}/stack_bag", SETS[args.set], args.rate, commands)
    if args.verdict:
        old, new = args.labels[:2], args.labels[2:]
        print("| Relay | Quantity | " + " | ".join(old) + " | Bound | " + " | ".join(new + ["Verdict"]) + " |")
        print("|" + "---|" * (6 + len(new)))
        for row in verdict_rows(args.out_dir, old, new):
            print("| " + " | ".join(row) + " |")
        return 0
    if not args.table:
        if len(args.labels) != 1:
            parser.error("one LABEL a run")
        (args.out_dir / args.labels[0]).mkdir(parents=True, exist_ok=True)
        inner = ["./scripts/container_run.sh", "python3", "tools/relay_jitter.py", "--inner", str(args.out_dir),
                 args.labels[0], "--set", args.set, "--rate", str(args.rate), "--bag", args.bag]
        for name in COMMANDS:
            inner += [f"--{name}", commands[name]]
        with (args.out_dir / args.labels[0] / "run.log").open("w") as log:
            status = subprocess.run(inner, cwd=REPOSITORY, stdout=log, stderr=subprocess.STDOUT).returncode
        if status != 0:
            print(f"relay_jitter: the run failed with {status}, see {args.out_dir / args.labels[0] / 'run.log'}")
            return status
    print("| Run | Relay | Profile | Rate | Inputs | Delay p50 / p95 / p99 / max, ms | Lost | Reordered "
          "| Core mean / max, % | RSS, MB |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for label in args.labels:
        for row in rows_of(args.out_dir / label):
            print("| " + " | ".join(row) + " |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
