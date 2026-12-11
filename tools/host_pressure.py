#!/usr/bin/env python3
"""The host's pressure beside a flight, and what stalled it.

host_pressure.py OUT
    every half second one line into OUT: the wall time, the gap since the line before, the kernel's stall totals
    (PSI some and full for memory and io, some for the cpu; microseconds), the direct-reclaim and compaction
    counters, and free, dirty and writeback memory (MiB). It reads /proc alone and writes one short line a sample,
    so it stalls as any writer to OUT's filesystem does: its own gaps are the measure. Runs until it is killed.

host_pressure.py --read OUT [HH:MM:SS HH:MM:SS]
    the record, whole or between two local times of day: the samples, every gap of 0.9 s or more with what the
    kernel's stall totals rose by inside it, and the totals' rise over the span.
"""
import sys
import time

COLUMNS = ("wall gap_s mem_some_us mem_full_us io_some_us io_full_us cpu_some_us allocstall_movable "
           "allocstall_normal compact_stall pgscan_direct free_mib dirty_mib writeback_mib")
PERIOD_S = 0.5
REPORTED_GAP_S = 0.9


def psi(name):
    totals = {}
    for line in open(f"/proc/pressure/{name}"):
        kind, *fields = line.split()
        totals[kind] = int(dict(field.split("=") for field in fields)["total"])
    return totals


def table(path, keys):
    found = {}
    for line in open(path):
        parts = line.replace(":", " ").split()
        if parts and parts[0] in keys:
            found[parts[0]] = int(parts[1])
    return [found.get(key, 0) for key in keys]


def sample(path):
    out = open(path, "a", buffering=1)
    out.write(f"# start {time.strftime('%F %T %z')} period {PERIOD_S} s; columns: {COLUMNS}\n")
    last = time.time()
    while True:
        time.sleep(PERIOD_S)
        now = time.time()
        memory, io, cpu = psi("memory"), psi("io"), psi("cpu")
        counters = table("/proc/vmstat", ["allocstall_movable", "allocstall_normal", "compact_stall", "pgscan_direct"])
        megabytes = [value // 1024 for value in table("/proc/meminfo", ["MemFree", "Dirty", "Writeback"])]
        out.write(f"{now:.2f} {now - last:.2f} {memory['some']} {memory['full']} {io['some']} {io['full']} "
                  f"{cpu['some']} " + " ".join(map(str, counters + megabytes)) + "\n")
        last = now


def read(path, start, end):
    def clock(row):
        return time.strftime("%H:%M:%S", time.localtime(float(row[0])))

    rows = [line.split() for line in open(path) if not line.startswith("#")]
    rows = [row for row in rows if start <= clock(row) <= end]
    if len(rows) < 2:
        print("no samples in the span")
        return
    print(f"{clock(rows[0])} to {clock(rows[-1])}: {len(rows)} samples")
    for before, row in zip(rows, rows[1:]):
        if float(row[1]) >= REPORTED_GAP_S:
            rise = [(int(row[k]) - int(before[k])) / 1e6 for k in (2, 3, 4, 5, 6)]
            print(f"  {clock(row)} gap {float(row[1]):.2f} s: memory some +{rise[0]:.2f} full +{rise[1]:.2f} s, "
                  f"io some +{rise[2]:.2f} full +{rise[3]:.2f} s, cpu some +{rise[4]:.2f} s")
    first, last = rows[0], rows[-1]
    rise = [(int(last[k]) - int(first[k])) / 1e6 for k in (2, 3, 4, 5)]
    print(f"  over the span: memory some +{rise[0]:.2f} full +{rise[1]:.2f} s, io some +{rise[2]:.2f} "
          f"full +{rise[3]:.2f} s; direct reclaim +{int(last[7]) - int(first[7]) + int(last[8]) - int(first[8])}, "
          f"compaction +{int(last[9]) - int(first[9])}; free {last[11]} MiB at its end")


def main():
    if len(sys.argv) >= 3 and sys.argv[1] == "--read":
        span = sys.argv[3:5] if len(sys.argv) >= 5 else ["00:00:00", "23:59:59"]
        read(sys.argv[2], *span)
    elif len(sys.argv) == 2:
        sample(sys.argv[1])
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
