#!/usr/bin/env python3
"""memory_surface_gap.py [--grid=PATH] [--out=DIR] [--jobs=N] [--every-second] FLIGHT[,TRUE_POSE_MEMORY]...

Where the planner reads the body's envelope in the obstacle memory's evidence and the truth leaves it room: how
far apart the two stand and what the distance is made of (specification K18; roadmap item 47, the patrol's stands
in a shaft's throat; the goal of 2026-12-18, part 3).

FLIGHT is a directory with a flight's (or a replay's) mppi/mppi_track.jsonl, its raw memory snapshots
(raw_snapshot_3d_revision_*.json) and the flight's gz_pose.csv. TRUE_POSE_MEMORY, where given, is a directory with
the snapshots of the memory laid from the same flight's scans by the true pose (tools/true_pose_bag.py, then
tools/replay_memory.sh).

The seconds read are tools/slow_clearance.py's: after the first 45 s, the vehicle under 0.5 m/s with a route
(planning_state planned), one tick a second, and of them the seconds the planner's chosen trajectory meets evidence
within 0.05 m of travel (contact_distance_m). What meets it is the rollout's body: the envelope, an upright
cylinder of radius 0.82 m, 0.23 m below and 0.35 m above the body's centre (the body itself is 0.55 m), read by
the conservative query of the distance field: the distance from the centre of the voxel a sample of the envelope
stands in to the centre of the nearest occupied voxel, less the sample's distance from its voxel's centre, less a
voxel's half diagonal, the least over the envelope's 75 samples (mppi_rollout_body.hpp, queryFootprint). A second
counts where the true body stands more than 0.05 m off the true location (a body on the pad touches by the truth
too).

In each such second five signed distances of the envelope are read (negative: the depth a cell stands inside it):
  true      the true envelope to the true location (the truth grid named by --grid=, the urban 0.0625 m grid
            unless given);
  voxel     the true envelope to the truth laid on the memory's own grid (a memory voxel holding any true surface
            is occupied whole): what a sensor without error at the true pose would lay;
  laid      the true envelope to the memory laid by the true pose (TRUE_POSE_MEMORY);
  memory    the estimated envelope (the track's pose, the autopilot's) to the flight's memory, voxel boxes exact;
  reading   the planner's conservative query of the estimated envelope in the flight's memory, rebuilt here from
            the snapshot's cells and not clamped at nought.
  laws      what the clearance laws read since specification K130: where the reading stands under the tube of
            the speed a contact is left at (0.075 m), the largest uniform inflation of the estimated envelope
            that clears the memory's occupied voxels, no more than that tube, the reading where it is the
            larger.
  body      what binds the laws' reference where the envelope stands in evidence: the body's (0.55 m) clearance
            at the estimate's height and half a metre lower and higher (K27), the least of the three, by the
            field's reading and by the laws' since K130.
The gap is true less reading, and its four shares sum to it by construction: the grid (true less voxel), the
laying beyond the voxel (voxel less laid: the sensor's range error and beam, the scan's time, the memory's own
laying rules), the estimate (laid less memory: the pose the scans were laid by against the pose the body is read
at) and the field's reading (memory less reading: what the conservative query takes off the exact distance to the
occupied voxels). Without TRUE_POSE_MEMORY the laying and the estimate are one figure. The rebuilt reading is
checked against the planner's own: the share of the seconds it reads a contact (at or under nought) in. Where
the track carries the laws' own answers at the vehicle (constrained_clearance_m with distance_to_constraint_m at
nought, constrained_body_clearance_m; a horizon's first sample is swept, so they stand at or under the rebuilt),
they are printed beside the rebuilt: in how many seconds each stands at or under 0.02 m. The gap
by the laws' reading (true less laws) is printed beside it: the field's reading is gone from it but for what the
band up to the departure tube and the inflation's measure leave.

A memory is read from the first snapshot stamped at or after the second (the snapshots come every 30 s; what the
memory holds is not forgotten by time). Beside the shares, for the cell of the memory that binds (the nearest to
the envelope or the deepest in it): where it stands (beside, above or below), the estimate's error against the
truth by axis in that second and over the 30 s before the snapshot the cell first stands in (its laying), and the
change of the error between the two along the direction from the body to the cell, which is what the estimate's
share should be were the cell laid once.

With --every-second every second of the flight with a route is read, slow or not, in contact or not: beside the
gap, in how many of them a reading stands over the true envelope's distance by more than 0.05 m and by how much
at the most, the field's reading and the laws' (what a reading may never do where the memory holds the surface).

Printed a flight: the seconds, the true body's distance, the gap at the median and the 95th percentile, the
shares at the mean (they sum to the mean gap), the binding cells' places, the estimate's error. With --out=DIR the
seconds go to DIR/NAME.csv. The flights are read in parallel (--jobs=, all cores but two unless given); the
batch's start, total and count are printed. Evaluation only: nothing of the truth reaches the vehicle."""
import bisect
import csv
import glob
import json
import os
import re
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
from validate_static_cooperative_scenario import CHUNK_SIZE, Occupancy3D  # noqa: E402

BODY_RADIUS_M, ENVELOPE_RADIUS_M, BELOW_M, ABOVE_M, CENTRE_M = 0.55, 0.82, 0.23, 0.35, 0.24
REACH_M = 1.5
DEPARTURE_TUBE_M = 0.075  # executed_horizon_clearance_3d.hpp, kOccupiedVoxelReadingM
SPAN = np.array([ENVELOPE_RADIUS_M + REACH_M + 0.3, ENVELOPE_RADIUS_M + REACH_M + 0.3, ABOVE_M + REACH_M + 0.3])


def samples(radius):
    """The query's samples of an upright footprint: the axis and two rings of twelve, three heights each."""
    return np.array([[-ring * np.sin(angle), ring * np.cos(angle), height]
                     for ring, count in ((0.0, 1), (0.5 * radius, 12), (radius, 12))
                     for angle in 2.0 * np.pi * np.arange(count) / count
                     for height in (-BELOW_M, 0.5 * (ABOVE_M - BELOW_M), ABOVE_M)])


SAMPLES = samples(ENVELOPE_RADIUS_M)
BODY_SAMPLES = samples(BODY_RADIUS_M)
LOCAL = np.arange(CHUNK_SIZE ** 3)
LOCAL_XYZ = np.stack([LOCAL % CHUNK_SIZE, (LOCAL // CHUNK_SIZE) % CHUNK_SIZE, LOCAL // CHUNK_SIZE ** 2], axis=1)
TRUTH = None
TRUTH_CHUNKS: dict = {}


def chunk_cells(index, words) -> np.ndarray:
    """The occupied cells of one chunk, as grid indices."""
    bits = np.unpackbits(np.asarray(words, dtype="<u8").view(np.uint8), bitorder="little")
    return LOCAL_XYZ[bits.astype(bool)] + np.asarray(index) * CHUNK_SIZE


def truth_cells(centre) -> np.ndarray:
    """The truth's occupied cells within reach of a body centred there."""
    b = TRUTH.bounds
    origin = np.array([b.origin_x_m, b.origin_y_m, b.origin_z_m])
    low = np.floor((centre - SPAN - origin) / b.resolution_m).astype(int)
    high = np.floor((centre + SPAN - origin) / b.resolution_m).astype(int)
    found = []
    for cx in range(low[0] // CHUNK_SIZE, high[0] // CHUNK_SIZE + 1):
        for cy in range(low[1] // CHUNK_SIZE, high[1] // CHUNK_SIZE + 1):
            for cz in range(low[2] // CHUNK_SIZE, high[2] // CHUNK_SIZE + 1):
                key = (cx, cy, cz)
                if key not in TRUTH_CHUNKS:
                    words = TRUTH.chunks.get(key)
                    TRUTH_CHUNKS[key] = None if words is None else chunk_cells(key, words)
                if TRUTH_CHUNKS[key] is not None:
                    found.append(TRUTH_CHUNKS[key])
    if not found:
        return np.zeros((0, 3), dtype=int)
    cells = np.concatenate(found)
    return cells[np.all((cells >= low) & (cells <= high), axis=1)]


def inflation_margin(cells, origin, resolution, centre, radius=ENVELOPE_RADIUS_M):
    """The largest uniform inflation of an upright cylinder (its radius and both extents grown alike) that clears a
    set of cells' boxes, as raw_occupancy_clearance_3d.hpp's rawBodyInflationMargin3D has it; nought where a
    box is met."""
    if len(cells) == 0:
        return REACH_M
    low = origin + cells * resolution
    high = low + resolution
    gap = np.maximum(np.maximum(low - centre, centre - high), 0.0)
    beside = np.hypot(gap[:, 0], gap[:, 1]) - radius
    over = np.maximum(low[:, 2] - (centre[2] + ABOVE_M), (centre[2] - BELOW_M) - high[:, 2])
    return float(np.min(np.maximum(np.maximum(beside, over), 0.0)))


def signed_distance(cells, origin, resolution, centre, radius=ENVELOPE_RADIUS_M):
    """An upright cylinder's signed distance to a set of cells: the least over them, the binding cell's direction
    from the cylinder (a unit vector) and its place. The nearest point of a cell is the one nearest the cylinder's
    axis and its mid-height, which is where both the radial and the vertical distance are least."""
    if len(cells) == 0:
        return REACH_M, np.zeros(3), "none", None
    low = origin + cells * resolution
    high = low + resolution
    point = np.clip(centre, low, high)
    middle = centre[2] + 0.5 * (ABOVE_M - BELOW_M)
    point[:, 2] = np.clip(middle, low[:, 2], high[:, 2])
    offset = point[:, :2] - centre[:2]
    radial = np.hypot(offset[:, 0], offset[:, 1])
    out = radial - radius
    up = np.maximum(centre[2] - BELOW_M - point[:, 2], point[:, 2] - centre[2] - ABOVE_M)
    distance = np.where((out > 0.0) | (up > 0.0), np.hypot(np.maximum(out, 0.0), np.maximum(up, 0.0)),
                        np.maximum(out, up))
    best = int(np.argmin(distance))
    if distance[best] >= REACH_M:
        return REACH_M, np.zeros(3), "none", None
    if up[best] >= out[best]:
        above = point[best, 2] > middle
        return float(distance[best]), np.array([0.0, 0.0, 1.0 if above else -1.0]), "above" if above else "below", \
            cells[best]
    direction = np.array([offset[best, 0], offset[best, 1], 0.0]) / max(radial[best], 1.0e-6)
    return float(distance[best]), direction, "beside", cells[best]


class Memory:
    """A directory's raw snapshots in time order; the cells of one are decoded when first asked for."""

    def __init__(self, directory):
        self.paths = []
        for path in glob.glob(os.path.join(directory, "raw_snapshot_3d_revision_*.json")):
            with open(path, "rb") as handle:
                handle.seek(max(0, os.path.getsize(path) - 4000))
                stamp = re.search(r'"stamp":\s*\{\s*"nanosec":\s*(\d+),\s*"sec":\s*(\d+)', handle.read().decode())
            if stamp is None:  # a snapshot written with another key order
                header = json.load(open(path))["header"]["stamp"]
                self.paths.append((header["sec"] + 1.0e-9 * header["nanosec"], path))
            else:
                self.paths.append((int(stamp.group(2)) + 1.0e-9 * int(stamp.group(1)), path))
        self.paths.sort()
        self.stamps = [stamp for stamp, _ in self.paths]
        self.loaded: dict = {}
        self.origin = None
        self.resolution = None
        self.bounds = None

    def cells(self, index):
        if index not in self.loaded:
            document = json.load(open(self.paths[index][1]))
            self.origin = np.array(document["grid"]["origin_m"])
            self.resolution = float(document["grid"]["resolution_m"])
            self.bounds = document["selection"]["bounds_m"]
            found = [chunk_cells(chunk["index"], [int(word, 16) for word in chunk["occupied_words_hex"]])
                     for chunk in document["chunks"]]
            cells = np.concatenate(found) if found else np.zeros((0, 3), dtype=int)
            seen = [chunk_cells(chunk["index"], [int(word, 16) for word in chunk["observed_words_hex"]])
                    for chunk in document["chunks"]]
            seen = np.concatenate(seen) if seen else np.zeros((0, 3), dtype=int)
            self.loaded[index] = (cells, np.sort(self.key(cells)), np.sort(self.key(seen)))
        return self.loaded[index]

    @staticmethod
    def key(cells):
        return cells[..., 0] + 100000 * (cells[..., 1] + 100000 * cells[..., 2])

    def reading(self, index, centre, footprint=SAMPLES):
        """The planner's conservative query of the envelope centred there, not clamped at nought; nan where a
        sample stands in a voxel the memory has not observed (the query is then of unknown space, no contact)."""
        cells, _, seen = self.cells(index)
        near = self.near(index, centre)
        points = centre + footprint
        own = np.floor((points - self.origin) / self.resolution).astype(int)
        place = np.searchsorted(seen, self.key(own))
        if np.any(place >= len(seen)) or np.any(seen[np.minimum(place, len(seen) - 1)] != self.key(own)):
            return np.nan
        if len(near) == 0:
            return REACH_M
        between = np.linalg.norm((own[:, None, :] - near[None, :, :]) * self.resolution, axis=2).min(axis=1)
        off_centre = np.linalg.norm(points - (self.origin + (own + 0.5) * self.resolution), axis=1)
        return float(np.min(between - off_centre - 0.5 * np.sqrt(3.0) * self.resolution))

    def at(self, stamp):
        """The index of the first snapshot at or after the stamp (the last one past the end)."""
        return min(bisect.bisect_left(self.stamps, stamp), len(self.stamps) - 1)

    def holds(self, centre):
        """Whether the snapshots' volume holds everything within a voxel of an envelope centred there."""
        if self.bounds is None:
            return True
        reach = np.array([ENVELOPE_RADIUS_M + 0.5, ENVELOPE_RADIUS_M + 0.5, ABOVE_M + 0.5])
        return bool(np.all(centre - reach >= self.bounds[:3]) and np.all(centre + reach <= self.bounds[3:]))

    def near(self, index, centre):
        cells = self.cells(index)[0]
        low = np.floor((centre - SPAN - self.origin) / self.resolution)
        high = np.floor((centre + SPAN - self.origin) / self.resolution)
        return cells[np.all((cells >= low) & (cells <= high), axis=1)]

    def first_with(self, cell, last):
        """The index of the first snapshot that holds the cell occupied, no later than `last`."""
        key = self.key(cell)
        for index in range(last + 1):
            keys = self.cells(index)[1]
            place = np.searchsorted(keys, key)
            if place < len(keys) and keys[place] == key:
                return index
        return last


def read_flight(spec, every_second=False):
    flight, _, true_memory = spec.partition(",")
    flight = flight.rstrip("/")
    name = os.path.basename(flight)
    pose = np.array([[float(v) for v in row[:4]] for row in csv.reader(open(os.path.join(flight, "gz_pose.csv")))])

    def true_centre(stamp):
        return np.array([np.interp(stamp, pose[:, 0], pose[:, 1]), np.interp(stamp, pose[:, 0], pose[:, 2]),
                         np.interp(stamp, pose[:, 0], pose[:, 3]) + CENTRE_M])

    ticks = []
    seconds = []
    last = -9.0
    last_tick = -9.0
    for line in open(os.path.join(flight, "mppi", "mppi_track.jsonl")):
        d = json.loads(line)
        stamp = d["stamp_ns"] * 1.0e-9
        if stamp - last_tick >= 0.2:
            last_tick = stamp
            ticks.append((stamp, *d["p"]))
        if stamp < 45.0 or stamp - last < 1.0 or d["planning_state"] != "planned" or \
                (d["actual_speed_mps"] > 0.5 and not every_second):
            continue
        last = stamp
        contact = d["contact_distance_m"]
        at_vehicle = d["distance_to_constraint_m"] == 0.0
        seconds.append((stamp, np.array(d["p"]), every_second or (contact is not None and 0.0 <= contact < 0.05),
                        d["constrained_clearance_m"] if at_vehicle else np.nan,
                        d.get("constrained_body_clearance_m", np.nan) if at_vehicle else np.nan))
    ticks = np.array(ticks)
    truth_at_ticks = np.stack([np.interp(ticks[:, 0], pose[:, 0], pose[:, 1]),
                               np.interp(ticks[:, 0], pose[:, 0], pose[:, 2]),
                               np.interp(ticks[:, 0], pose[:, 0], pose[:, 3]) + CENTRE_M], axis=1)
    error = ticks[:, 1:4] - truth_at_ticks
    flying = ticks[:, 0] >= 45.0

    memory = Memory(flight)
    laid = Memory(true_memory) if true_memory else None
    grid = TRUTH.bounds
    grid_origin = np.array([grid.origin_x_m, grid.origin_y_m, grid.origin_z_m])
    rows = []
    outside = 0
    for stamp, estimated, held, stack_envelope, stack_body in seconds:
        if not held or not memory.stamps:
            continue
        centre = true_centre(stamp)
        fine = truth_cells(centre)
        body_distance = signed_distance(fine, grid_origin, grid.resolution_m, centre, BODY_RADIUS_M)[0]
        if body_distance <= 0.05:
            continue
        true_distance = signed_distance(fine, grid_origin, grid.resolution_m, centre)[0]
        index = memory.at(stamp)
        memory.cells(index)
        if not memory.holds(estimated):
            outside += 1
            continue
        coarse = np.unique(np.floor((grid_origin + (fine + 0.5) * grid.resolution_m - memory.origin)
                                    / memory.resolution).astype(int), axis=0)
        voxel_distance = signed_distance(coarse, memory.origin, memory.resolution, centre)[0]
        near = memory.near(index, estimated)
        memory_distance, direction, place, cell = signed_distance(near, memory.origin, memory.resolution, estimated)
        reading = memory.reading(index, estimated)
        laws = reading
        if reading < DEPARTURE_TUBE_M:
            # A cell inside the envelope keeps its depth: the gap is read against the reading not clamped.
            margin = inflation_margin(near, memory.origin, memory.resolution, estimated)
            laws = max(reading, min(margin if margin > 0.0 else memory_distance, DEPARTURE_TUBE_M))
        body_bound, body_laws = np.inf, np.inf
        for shift in (0.0, -0.5, 0.5):
            lifted = estimated + np.array([0.0, 0.0, shift])
            bound = memory.reading(index, lifted, BODY_SAMPLES)
            if np.isnan(bound):
                continue
            bound = max(bound, 0.0)
            read = bound
            if bound < DEPARTURE_TUBE_M:
                read = max(bound, min(inflation_margin(memory.near(index, lifted), memory.origin, memory.resolution,
                                                       lifted, BODY_RADIUS_M), DEPARTURE_TUBE_M))
            body_bound, body_laws = min(body_bound, bound), min(body_laws, read)
        laid_distance = np.nan
        if laid is not None and laid.stamps:
            laid_index = laid.at(stamp)
            laid.cells(laid_index)
            laid_distance = signed_distance(laid.near(laid_index, centre), laid.origin, laid.resolution, centre)[0]
        now = estimated - centre
        laying = np.full(3, np.nan)
        if cell is not None:
            first = memory.first_with(cell, index)
            begin = memory.stamps[first - 1] if first > 0 else memory.stamps[first] - 30.0
            window = (ticks[:, 0] > begin) & (ticks[:, 0] <= memory.stamps[first])
            if window.any():
                laying = error[window].mean(axis=0)
        rows.append([stamp, body_distance, true_distance, voxel_distance, laid_distance, memory_distance, reading,
                     place, *now, *laying, float(np.dot(now - laying, direction)), laws, body_bound, body_laws,
                     stack_envelope, stack_body])
    return name, len(seconds), sum(1 for second in seconds if second[2]), outside, rows, error[flying], \
        bool(true_memory)


def report(name, read, held, outside, rows, error, with_laid):
    if not rows:
        return f"{name}: {read} s under 0.5 m/s with a route, {held} with the envelope in the memory's evidence, " \
               f"none of them read ({outside} outside the snapshots' volume, the rest with the true body within " \
               f"0.05 m of the truth)"
    a = np.array([[*row[1:7], *row[8:20]] for row in rows], dtype=float)
    places = [row[7] for row in rows]
    known = ~np.isnan(a[:, 5])
    text = (f"{name}: " + ("the flights' seconds together, " if name == "ALL" else
                           f"{read} s with a route (every second read), " if read == held else
                           f"{read} s under 0.5 m/s with a route, {held} with the envelope in the memory's "
                           f"evidence, ")
            + f"{len(rows)} of them read: the true body over 0.05 m off the truth ({int((a[:, 0] > 0.25).sum())} over "
            f"0.25 m) and inside the snapshots' volume ({outside} outside it); the true body's distance {np.median(a[:, 0]):.2f} m at the median; the rebuilt reading "
            f"is a contact in {int((a[known, 5] <= 0.0).sum())} of {int(known.sum())} seconds "
            f"({len(rows) - int(known.sum())} of unknown space)")
    if not known.any():
        return text
    a = a[known]
    gap = a[:, 1] - a[:, 5]
    text += (f"; the envelope: true {np.median(a[:, 1]):+.2f} m at the median, exact to the memory "
             f"{np.median(a[:, 4]):+.2f}, read {np.median(a[:, 5]):+.2f}; the gap {np.median(gap):.2f} m at the "
             f"median, {np.percentile(gap, 95):.2f} at the 95th percentile, {gap.mean():.3f} at the mean = the grid "
             f"{np.mean(a[:, 1] - a[:, 2]):+.3f}")
    if with_laid:
        text += (f" + the laying beyond the voxel {np.mean(a[:, 2] - a[:, 3]):+.3f} + the estimate "
                 f"{np.mean(a[:, 3] - a[:, 4]):+.3f}")
    else:
        text += f" + the laying and the estimate {np.mean(a[:, 2] - a[:, 4]):+.3f}"
    places = [place for place, keep in zip(places, known) if keep]
    after = a[:, 1] - a[:, 13]
    over = [a[:, column] - a[:, 1] for column in (5, 13)]
    text += (f" + the field's reading {np.mean(a[:, 4] - a[:, 5]):+.3f}; over the true distance by more than "
             f"0.05 m: the field's reading in {int((over[0] > 0.05).sum())} seconds ({max(over[0].max(), 0.0):.2f} m "
             f"at the most), the laws' in {int((over[1] > 0.05).sum())} ({max(over[1].max(), 0.0):.2f} m); by the "
             f"laws' reading (K130) the gap "
             f"{np.median(after):.2f} m at the median, {np.percentile(after, 95):.2f} at the 95th percentile, "
             f"{after.mean():.3f} at the mean, a contact (at or under 0.02 m) in {int((a[:, 13] <= 0.02).sum())} of "
             f"{len(a)} seconds against {int((a[:, 5] <= 0.02).sum())}; the body's clearance as the laws read "
             f"it (K27's three heights): a contact (at or under 0.02 m) in {int((a[:, 15] <= 0.02).sum())} seconds "
             f"against {int((a[:, 14] <= 0.02).sum())} by the field's reading, at the departure tube or over it in "
             f"{int((a[:, 15] >= DEPARTURE_TUBE_M - 1.0e-9).sum())} against "
             f"{int((a[:, 14] >= DEPARTURE_TUBE_M - 1.0e-9).sum())}; the track's own answers at the vehicle: the "
             f"envelope at or under 0.02 m in {int((a[:, 16] <= 0.02).sum())} of "
             f"{int((~np.isnan(a[:, 16])).sum())} seconds, the body in {int((a[:, 17] <= 0.02).sum())} of "
             f"{int((~np.isnan(a[:, 17])).sum())}; the binding cell beside "
             f"{places.count('beside')}, above {places.count('above')}, below {places.count('below')}; the estimate "
             f"less the truth in these seconds (x, y, z at the median) {np.median(a[:, 6]):+.2f} "
             f"{np.median(a[:, 7]):+.2f} {np.median(a[:, 8]):+.2f} m, at the binding cells' laying "
             f"{np.nanmedian(a[:, 9]):+.2f} {np.nanmedian(a[:, 10]):+.2f} {np.nanmedian(a[:, 11]):+.2f}, the change "
             f"toward the cell {np.nanmean(a[:, 12]):+.3f} m at the mean; over the flight the estimate's error "
             f"|x| |y| |z| at the median {np.median(np.abs(error), axis=0).round(2).tolist()}, at the 95th "
             f"percentile {np.percentile(np.abs(error), 95, axis=0).round(2).tolist()}, z from "
             f"{error[:, 2].min():+.2f} to {error[:, 2].max():+.2f}")
    return text


def main() -> int:
    global TRUTH
    grid = "log/tools/scm/part5/inspection/truth0625/urban_r00625.occupancy3d"
    out = None
    jobs = max(1, (os.cpu_count() or 4) - 2)
    flights = []
    every_second = False
    for argument in sys.argv[1:]:
        if argument.startswith("--grid="):
            grid = argument.split("=", 1)[1]
        elif argument.startswith("--out="):
            out = argument.split("=", 1)[1]
        elif argument.startswith("--jobs="):
            jobs = int(argument.split("=", 1)[1])
        elif argument == "--every-second":
            every_second = True
        else:
            flights.append(argument)
    if not flights:
        print(__doc__)
        return 2
    TRUTH = Occupancy3D.load(Path(grid))
    started = time.time()
    print(f"BATCH start {time.strftime('%H:%M:%S')} flights {len(flights)} jobs {min(jobs, len(flights))}", flush=True)
    pooled = []
    pooled_error = []
    laid_everywhere = True
    with ProcessPoolExecutor(max_workers=min(jobs, len(flights))) as pool:
        pending = [pool.submit(read_flight, flight, every_second) for flight in flights]
        for done, future in enumerate(as_completed(pending), start=1):
            name, read, held, outside, rows, error, with_laid = future.result()
            print(report(name, read, held, outside, rows, error, with_laid), flush=True)
            print(f"BATCH done {done} of {len(flights)} after {time.time() - started:.0f} s", flush=True)
            pooled += rows
            pooled_error.append(error)
            laid_everywhere = laid_everywhere and with_laid
            if out:
                os.makedirs(out, exist_ok=True)
                with open(os.path.join(out, f"{name}.csv"), "w", newline="") as handle:
                    writer = csv.writer(handle)
                    writer.writerow(["stamp_s", "true_body_m", "true_m", "voxel_m", "laid_m", "memory_m",
                                     "reading_m", "binding", "error_x_m",
                                     "error_y_m", "error_z_m", "laying_error_x_m", "laying_error_y_m",
                                     "laying_error_z_m", "change_toward_cell_m", "laws_m",
                                     "body_bound_m", "body_laws_m", "track_envelope_m", "track_body_m"])
                    writer.writerows(rows)
    if len(flights) > 1:
        print(report("ALL", 0, 0, 0, pooled, np.concatenate(pooled_error), laid_everywhere), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
