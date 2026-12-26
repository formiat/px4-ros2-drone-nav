#!/usr/bin/env python3
"""Validate the production MPPI headless navigation contract."""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path


SCRIPT_DIRECTORY = Path(__file__).resolve().parent
if str(SCRIPT_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIRECTORY))

from headless_topology_validation import (
    parse_route_volume_bounds,
    validate_observed_3d_route_volume,
)
from controller_dynamics_evidence import validate_controller_dynamics  # noqa: E402
from resource_budget_evidence import validate_resource_budget  # noqa: E402
from world_enclosure import validate_scenario_inside  # noqa: E402
from runtime_manifest import autopilot_exited_in_flight, read_manifest  # noqa: E402
from headless_runtime_evidence import (
    OPEN_SKY_WORLDS,
    planner_flight_space_m,
    validate_goal_reached_in_truth,
    VOID_GOAL_SCENARIOS,
    validate_injected_goal_unreachable_in_truth,
    validate_localization_profile,
    validate_mean_flight_speed,
    validate_no_entry_into_dense_smoke,
    validate_standoff_from_heat_sources,
    validate_persistent_3d_acceptance_metrics,
    validate_runtime_manifest,
)


CRITICAL_PX4_PATTERN = re.compile(
    r"(?:ERROR \[|Critical failure|Segmentation fault)",
    re.IGNORECASE,
)
# The simulated autopilot's own IMU stream stopped for longer than its sensor
# validator waits (specification A15): the simulator did not feed it, its
# estimate of height left the truth and the vehicle sank out of a hover onto
# the floor under an unchanged setpoint (r4256: a hole of 140 ms after 36
# minutes of flight, one flight of the 844 kept). A real autopilot's IMU sits
# on its own board; nothing the vehicle did after the hole is the stack's.
AUTOPILOT_IMU_TIMEOUT_PATTERN = re.compile(r"ERROR \[sensors\] (?:Accel|Gyro) #\d+ fail:\s+TIMEOUT")
# The simulated autopilot's level left the truth while the vehicle stood on its
# pad, before the stack gave it anything (specification A18): the autopilot's
# process is not locked to the simulator's clock, and a host that gives it too
# little CPU leaves its attitude drifting at rest. The lidar estimator takes the
# autopilot's level as its outside level (K45) and leaves the pad after it; the
# vehicle that still arms lifts on that estimate (a runner of CI, a rotor on the
# staging area). Measured in the first half second of the records: 0.06 degrees
# on a host that carries the flight (r5882, r5883), 7.6 to 16 on one that does
# not (r5884, r5885: two CPUs).
AUTOPILOT_REST_TILT_LIMIT_DEG = 2.0
AUTOPILOT_REST_WINDOW_S = 0.5


def autopilot_tilt_off_truth_at_rest_deg(run_directory: Path) -> float | None:
    """The most the autopilot's tilt differs from the true one in the first half second of the flight's records
    (px4_attitude.csv: stamp, roll, pitch, yaw; gz_pose.csv: stamp, position, quaternion w x y z), while the
    vehicle stands where its truth record began; none without both records or where the vehicle already moves."""

    def rows(path: Path) -> list[list[float]]:
        try:
            with path.open(newline="", encoding="utf-8") as stream:
                parsed = []
                for row in csv.reader(stream):
                    try:
                        parsed.append([float(value) for value in row])
                    except ValueError:
                        continue
                return parsed
        except OSError:
            return []

    attitude = [row for row in rows(run_directory / "px4_attitude.csv") if len(row) >= 3]
    truth = [row for row in rows(run_directory / "gz_pose.csv") if len(row) >= 8]
    if not attitude or not truth:
        return None
    truth = [row for row in truth if row[0] - truth[0][0] <= AUTOPILOT_REST_WINDOW_S]
    if any(math.dist(row[1:4], truth[0][1:4]) > 0.05 for row in truth):
        return None
    true_tilt = max(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (row[5] ** 2 + row[6] ** 2)))) for row in truth)
    window = [row for row in attitude if row[0] - attitude[0][0] <= AUTOPILOT_REST_WINDOW_S]
    return max(
        abs(math.degrees(math.acos(max(-1.0, min(1.0, math.cos(row[1]) * math.cos(row[2])))) - true_tilt))
        for row in window
    )
# Under the step controller every sensor's noise but the IMU's is removed from
# the vehicle model (roadmap item 36), and the autopilot's validator marks the
# noiseless barometer and magnetometer stale at rest, their values repeating;
# the vision is the autopilot's height and heading, so the lines are the
# mode's, not a fault.
STEP_CONTROLLER_SENSORS_STALE = re.compile(
    r"ERROR \[vehicle_(?:air_data|magnetometer)\] (?:BARO|MAG) #\d+ failed:\s+STALE!")


def parse_bool(value: str) -> bool | None:
    normalized = value.strip().lower()
    if not normalized:
        return None
    if normalized in {"1", "true", "yes", "on"}:
        return True
    if normalized in {"0", "false", "no", "off"}:
        return False
    raise ValueError(f"invalid boolean value: {value}")


def require(label: str, text: str, pattern: str, errors: list[str]) -> None:
    if re.search(pattern, text):
        print(f"OK: {label}")
    else:
        errors.append(f"FAIL: {label}")


def require_count(
    label: str, text: str, pattern: str, minimum: int, errors: list[str]
) -> None:
    count = len(re.findall(pattern, text))
    if count >= minimum:
        print(f"OK: {label} ({count})")
    else:
        errors.append(f"FAIL: {label} ({count} < {minimum})")


def read_text(path: Path) -> str:
    return path.read_text(encoding="utf-8", errors="replace")


def validate_execution_chain(ros_log: str, errors: list[str]) -> None:
    """Require a mission route, publication, offboard admission, and application."""
    require(
        "mission-reaching persistent route is active",
        ros_log,
        r"PRODUCTION_MPPI_TICK .*target_source=persistent_route_3d.*"
        r"route_reaches_mission_goal=true|"
        r"PRODUCTION_MPPI_TICK .*route_reaches_mission_goal=true.*"
        r"target_source=persistent_route_3d",
        errors,
    )
    require(
        "published collision-free planned horizon",
        ros_log,
        r"PRODUCTION_MPPI_TICK .*execution_mode=planned execution_reason=none "
        r"execution_published=true .*finite_path_validation_status=valid .*"
        r"raw_invalidation_active=false",
        errors,
    )
    published = set(re.findall(
        r"EXECUTION_HORIZON published=true producer=([1-9][0-9]*) sequence=([1-9][0-9]*)",
        ros_log,
    ))
    accepted = set(re.findall(
        r"EXECUTION_HORIZON accepted=true producer=([1-9][0-9]*) sequence=([1-9][0-9]*) mode=planned",
        ros_log,
    ))
    applied = set(re.findall(
        r"OFFBOARD_PLANNED_HORIZON_APPLIED producer=([1-9][0-9]*) sequence=([1-9][0-9]*)",
        ros_log,
    ))
    chain = published & accepted & applied
    if chain:
        print(f"OK: exact planner horizon is accepted and applied ({len(chain)})")
    else:
        errors.append("FAIL: exact planner horizon is accepted and applied")
    require(
        "measured execution route progress is positive",
        ros_log,
        r"PRODUCTION_MPPI_TICK .*"
        r"liveness_actual_route_progress_m=(?:0\.0*[1-9][0-9]*|[1-9][0-9]*(?:\.[0-9]+)?) "
        r"liveness_route_progress_used=true",
        errors,
    )


def validate_mapping_pipeline(
    ros_log: str,
    lidar_profile: str,
    expected_memory: bool | None,
    enable_lidar_debug: bool,
    errors: list[str],
    misses_required: bool = True,
) -> None:
    del lidar_profile  # the 3D lidar is the only profile
    # A survey may never leave the building it surveys, where every ray returns
    # (r2820: 47 scans, misses=0 in each, the survey done at 23 s in the hall).
    scan_pattern = (
        r"LIDAR3D_MEMORY accepted=true stamp_ns=[1-9][0-9]* .*"
        r"hits=[1-9][0-9]* "
        + (r"misses=[1-9][0-9]*" if misses_required else r"misses=[0-9]+")
    )
    update_pattern = (
        r"ONLINE_OCCUPANCY3D_UPDATE .*revision=[1-9][0-9]* .*"
        r"(?:snapshot=true|delta=true)"
    )
    memory_activity_pattern = (
        r"LIDAR3D_(?:CURRENT_SCAN|MEMORY) accepted=true|"
        r"ONLINE_OCCUPANCY3D_UPDATE"
    )
    scan_label = "3D obstacle memory receives timestamped hit/miss scans"
    update_label = "revisioned Occupancy3D snapshots or deltas are published"

    if expected_memory is not False:
        require(scan_label, ros_log, scan_pattern, errors)
        require(update_label, ros_log, update_pattern, errors)
    elif re.search(memory_activity_pattern, ros_log):
        errors.append("FAIL: obstacle memory is disabled")
    else:
        print("OK: obstacle memory is disabled")

    if not enable_lidar_debug:
        return
    require(
        "current 3D lidar cloud is published",
        ros_log,
        r"LIDAR3D_CURRENT_SCAN accepted=true .*debug=true",
        errors,
    )
    require(
        "selected-spectator accumulated 3D memory cloud is published",
        ros_log,
        r"ONLINE_OCCUPANCY3D_UPDATE .*debug_cloud=true",
        errors,
    )


def validate_cooperative_traffic(
    ros_log: str,
    expected_vehicles: int,
    expected_memory: bool | None,
    errors: list[str],
    lidar_profile: str,
) -> None:
    require(
        "cooperative ground truth is restricted to the referee",
        ros_log,
        r"COOPERATIVE_GROUND_TRUTH_BOUNDARY verified=true",
        errors,
    )
    require(
        "cooperative navigation and physical coordinates are aligned",
        ros_log,
        r"SIMULATION_TRUTH_ALIGNMENT ready=true failure_confirmed=false "
        r"reason=aligned",
        errors,
    )
    require_count(
        "cooperative agents publish independent flight intents",
        ros_log,
        r"COOPERATIVE_AGENT_READY vehicle_id='civilian_[0-9]+'",
        expected_vehicles,
        errors,
    )
    require(
        "cooperative readiness barrier observes all intents",
        ros_log,
        rf"COOPERATIVE_TRAFFIC_MISSION state=running "
        rf"vehicle_count={expected_vehicles} .*all_intents_ready=true",
        errors,
    )
    require_count(
        "all cooperative vehicles physically settle at their own goals",
        ros_log,
        r"COOPERATIVE_GOAL_HOLD_CONFIRMED vehicle_id='civilian_[0-9]+'",
        expected_vehicles,
        errors,
    )
    result = re.search(
        r"MISSION_RESULT success=true mission=cooperative_traffic "
        r"outcome=all_goals_reached vehicle_count=([0-9]+) "
        r"minimum_physical_separation_m=([0-9.]+) .*"
        r"desired_separation_m=([0-9.]+) "
        r"desired_separation_violation_events=([0-9]+) .*"
        r"physical_collisions=0 building_collisions=0",
        ros_log,
    )
    if result is None:
        errors.append("FAIL: cooperative traffic reports a complete physical result")
    elif int(result.group(1)) != expected_vehicles:
        errors.append("FAIL: cooperative result vehicle count matches the scenario")
    else:
        print(
            "OK: cooperative traffic reaches all goals "
            f"(minimum separation {float(result.group(2)):.3f} m, "
            f"soft-target violations {int(result.group(4))})"
        )
    if re.search(
        r"COOPERATIVE_VEHICLE_DESTROYED referee_observed=true|"
        r"MISSION_RESULT success=false mission=cooperative_traffic",
        ros_log,
    ):
        errors.append("FAIL: cooperative traffic contains a physical loss")
    else:
        print("OK: cooperative traffic has no vehicle destruction")
    if expected_memory is True:
        del lidar_profile  # the 3D lidar is the only profile
        peer_filter_pattern = (
            r"COOPERATIVE_PEER_LIDAR_FILTER3D filtered_beams=[0-9]+ "
            r"known_peers=[1-9][0-9]* forgotten_voxels=[0-9]+"
        )
        require(
            "cooperative peer memory filtering is active",
            ros_log,
            peer_filter_pattern,
            errors,
        )


def validate_building_collisions(ros_log: str, errors: list[str]) -> None:
    collisions = sorted(
        set(
            re.findall(
                r"VEHICLE_DESTROYED role=[0-9]+ vehicle_id='([^']*)' "
                r"cause=physical_collision .*?obstacle_collision='([^']*"
                r"(?:building|passage_structure_)[^']*)'",
                ros_log,
            )
        )
    )
    if not collisions:
        print("OK: no vehicle collided with a static world obstacle")
        return
    for vehicle_id, obstacle in collisions:
        vehicle_label = vehicle_id or "default_vehicle"
        errors.append(
            f"FAIL: {vehicle_label} collided with static world obstacle '{obstacle}'"
        )


RETURN_TRIGGERS = ("topological", "battery", "unreliable_light")


GOAL_GIVEN_UP_PATTERN = re.compile(r"GOAL_UNREACHABLE trigger=")


def validate_return_home(ros_log: str, injected: bool, errors: list[str],
                         allowed_triggers: tuple[str, ...] = RETURN_TRIGGERS) -> None:
    """Roadmap items 19 and 17. A return home counts as the outcome asked for
    only in a flight whose manifest asks for it (a goal made unreachable, a
    failing light, a low battery), by one of the triggers allowed; in every
    other flight the vehicle returned rather than reached, which fails the
    mission as an incomplete one does."""
    returned = re.search(r"GOAL_UNREACHABLE trigger=(\w+)", ros_log)
    if not injected:
        if returned is not None:
            errors.append("FAIL: the vehicle reached its goal rather than returned "
                          f"home (trigger={returned.group(1)})")
        return
    if returned is None:
        errors.append("FAIL: the injected unreachability is proven and the goal "
                      "given up (no GOAL_UNREACHABLE)")
        return
    trigger = returned.group(1)
    if trigger not in allowed_triggers:
        errors.append(f"FAIL: the goal is given up by one of {', '.join(allowed_triggers)} "
                      f"(got '{trigger}')")
    else:
        print(f"OK: the goal was given up by the {trigger} trigger")
    require(
        "the vehicle returned to the start and the monitor reported it",
        ros_log,
        r"MISSION_RESULT success=false reason='goal_unreachable_returned'",
        errors,
    )
    require(
        "the arrival at the start was acknowledged as a goal's",
        ros_log,
        r"MISSION_WAYPOINT_REACHED completed_index=0 waypoint_count=1 .*terminal=true",
        errors,
    )


def validate_mission_landing(ros_log: str, errors: list[str]) -> None:
    """Specification K30: a mission that reached its goal or came home ends with a
    landing there and the autopilot's disarm."""
    if re.search(r"MISSION_LANDED disarmed=true", ros_log) is None:
        errors.append("FAIL: the vehicle landed and disarmed at the mission's end")
    else:
        print("OK: the vehicle landed and disarmed at the mission's end")


def validate_inspection(ros_log: str, errors: list[str], notes: list[str]) -> None:
    """Roadmap item 47 (specification F25): an inspection ends with its passes flown (INSPECTION_DONE)
    and the vehicle home by the mission's own `home`, which the monitor reports as the survey's. It is
    no flight to a goal: the operator's `home` at its end is no goal given up, and its mean speed is a
    figure. Its result is R11's, measured against the truth by `tools/inspection_coverage.py`."""
    done = re.search(r"INSPECTION_DONE [^\n]*", ros_log)
    if done is not None:
        print(f"OK: the inspection's passes were flown: {done.group(0)}")
    else:
        errors.append("FAIL: the inspection's passes were flown (INSPECTION_DONE)")
    require("the inspection came home and the monitor reported it", ros_log,
            r"MISSION_RESULT success=true reason='survey_home'", errors)
    notes.append("NOTE: the inspection's result is R11's, measured against the truth "
                 "(tools/inspection_coverage.py)")


def validate_survey(ros_log: str, errors: list[str], notes: list[str], run_directory: Path | None,
                    truth_occupancy_3d: str, overrides: dict, lidar_navigation: bool) -> None:
    """Roadmap item 34 (specification F20): the survey ends with no frontier left in the volume's
    reachable component (SURVEY_DONE), or by the battery's return (K32); the vehicle comes home by its own
    track and the monitor reports it; the coverage of the truth's flyable cells within the sensor's reach of
    the flown path, read from the memory's last snapshot, stands above the figure asked for."""
    done = re.search(r"SURVEY_DONE [^\n]*", ros_log)
    battery = re.search(r"GOAL_UNREACHABLE trigger=(battery|main_battery)", ros_log)
    if done is not None:
        print(f"OK: the survey ended with no frontier left: {done.group(0).split(']: ')[-1]}")
    elif battery is not None:
        notes.append(f"FAIL: the survey ended by the {battery.group(1)} return, frontiers left")
    else:
        errors.append("FAIL: the survey ended (SURVEY_DONE, or the battery's return)")
    require("the survey came home and the monitor reported it", ros_log,
            r"MISSION_RESULT success=true reason='survey_home'", errors)
    if run_directory is None or not truth_occupancy_3d or not Path(truth_occupancy_3d).is_file():
        errors.append("FAIL: the survey's coverage needs the run's records and the truth grid")
        return
    volume = overrides.get("RAW_SNAPSHOT_BOUNDS_M", "")
    reach = 35.0 if lidar_navigation else 6.4
    try:
        import survey_coverage
        scenario = overrides.get("POINT_TO_POINT_SCENARIO_PATH", "")
        band, offset = (survey_coverage.scenario_frame(Path(scenario)) if scenario
                        else (None, (0.0, 0.0, 0.0)))
        figures = survey_coverage.survey_figures(
            run_directory, Path(truth_occupancy_3d),
            [float(v) for v in volume.split(",")] if volume else None, reach,
            band=band, truth_offset=offset)
    except (FileNotFoundError, ValueError) as error:
        errors.append(f"FAIL: the survey's coverage is read from the memory's snapshot ({error})")
        return
    minimum = float(overrides.get("SURVEY_COVERAGE_MINIMUM", "0") or 0.0)
    coverage = figures.get("volume_coverage")
    line = (f"the survey covered {coverage:.1%} of the volume's truth flyable cells reachable from the path "
            f"({figures.get('truth_reachable_cells', 0)} cells), {figures.get('coverage', 0.0):.1%} of those "
            f"within {reach:g} m of the flown path ({figures.get('truth_target_cells', 0)} cells); "
            f"{figures['path_m']:.0f} m flown; {figures['frontier_cells']} frontier cells in "
            f"{figures['clusters']} clusters left, {figures['clusters_with_goal']} with a vantage; "
            f"required {minimum:.0%} of the volume")
    if coverage is None:
        errors.append("FAIL: the survey's coverage is read against the truth (no path inside the volume)")
    elif coverage < minimum:
        errors.append("FAIL: " + line)
    else:
        print("OK: " + line)


def validate_point_to_point_waypoints(ros_log: str, errors: list[str]) -> None:
    result = re.search(
        r"MISSION_RESULT success=true .*waypoint_count=([0-9]+) "
        r"completed_waypoints=([0-9]+)",
        ros_log,
    )
    if result is None:
        errors.append("FAIL: point-to-point mission reports waypoint completion")
        return
    waypoint_count = int(result.group(1))
    completed_waypoints = int(result.group(2))
    reached_events = len(
        re.findall(
            r"MISSION_WAYPOINT_REACHED completed_index=[0-9]+ "
            r"waypoint_count=[0-9]+",
            ros_log,
        )
    )
    if waypoint_count < 1:
        errors.append("FAIL: point-to-point mission has at least one waypoint")
    elif completed_waypoints != waypoint_count:
        errors.append(
            "FAIL: point-to-point mission completes every configured waypoint "
            f"({completed_waypoints} != {waypoint_count})"
        )
    elif reached_events < waypoint_count:
        errors.append(
            "FAIL: point-to-point mission logs every waypoint arrival "
            f"({reached_events} < {waypoint_count})"
        )
    else:
        print(
            "OK: point-to-point mission completes every waypoint "
            f"({completed_waypoints}/{waypoint_count})"
        )


def scenario_world_name(scenario_path: str, errors: list[str]) -> str:
    """The name of the scenario's canonical world (its file's name up to the
    first dot), which the speed's norm is kept by (R8 on the open sky's world,
    the measured targets); empty without a scenario, and a scenario that
    cannot be read is reported."""
    if not scenario_path:
        return ""
    try:
        return Path(json.loads(Path(scenario_path).read_text(encoding="utf-8"))[
            "canonical_world"]).name.split(".")[0]
    except (OSError, KeyError, ValueError) as error:
        errors.append(f"FAIL: the scenario names its canonical world ({error})")
        return ""


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Validate production MPPI headless run logs."
    )
    parser.add_argument("--ros-log", required=True, type=Path)
    parser.add_argument("--px4-log", required=True, action="append", type=Path)
    parser.add_argument(
        "--mission-type",
        choices=("point_to_point", "survey", "cooperative_traffic"),
        default="point_to_point",
    )
    parser.add_argument("--expected-vehicles", type=int, default=0)
    parser.add_argument("--expected-static", default="")
    parser.add_argument("--expected-memory", default="")
    parser.add_argument(
        "--lidar-profile", choices=("3d",), default="3d"
    )
    parser.add_argument(
        "--require-observed-3d-route-volume-crossing", action="store_true"
    )
    parser.add_argument(
        "--observed-3d-route-volume-bounds-m",
        type=parse_route_volume_bounds,
    )
    parser.add_argument("--runtime-manifest", type=Path)
    parser.add_argument(
        "--require-persistent-3d-acceptance", action="store_true"
    )
    parser.add_argument("--enable-lidar-debug", default="true")
    parser.add_argument("--mission-check", action="store_true")
    parser.add_argument("--allow-mission-failure", action="store_true")
    args = parser.parse_args()
    if (
        args.require_observed_3d_route_volume_crossing
        and args.observed_3d_route_volume_bounds_m is None
    ):
        parser.error(
            "--require-observed-3d-route-volume-crossing requires "
            "--observed-3d-route-volume-bounds-m"
        )
    if args.require_persistent_3d_acceptance and args.runtime_manifest is None:
        parser.error(
            "--require-persistent-3d-acceptance requires --runtime-manifest"
        )

    # A flight whose autopilot left before it ended is void (specification
    # A15): nothing the vehicle did after that is the stack's.
    try:
        autopilot_exited = args.runtime_manifest is not None and autopilot_exited_in_flight(
            read_manifest(args.runtime_manifest)
        )
    except (OSError, ValueError):
        # No manifest to read, or not one of ours: the checks below say so.
        autopilot_exited = False
    if autopilot_exited:
        print("VOID: autopilot exited in flight; the flight does not count and is flown again")
        return 1

    ros_log = read_text(args.ros_log)
    px4_logs = [read_text(path) for path in args.px4_log]
    px4_log = "\n".join(px4_logs)
    if AUTOPILOT_IMU_TIMEOUT_PATTERN.search(px4_log):
        print("VOID: autopilot lost its IMU stream in flight; the flight does not count and is flown again")
        return 1
    rest_tilt_deg = (
        autopilot_tilt_off_truth_at_rest_deg(args.runtime_manifest.parent)
        if args.runtime_manifest is not None
        else None
    )
    if rest_tilt_deg is not None and rest_tilt_deg > AUTOPILOT_REST_TILT_LIMIT_DEG:
        print(f"VOID: autopilot's level is {rest_tilt_deg:.1f} deg off the truth on the pad before the stack's "
              "first estimates; the flight does not count and is flown again")
        return 1
    expected_static = parse_bool(args.expected_static)
    expected_memory = parse_bool(args.expected_memory)
    enable_lidar_debug = parse_bool(args.enable_lidar_debug) is not False
    # The project has two requirements and the check fails on nothing else:
    # the vehicle does not crash and completes its mission, and its mean flight
    # speed exceeds the figure of its sensor set. What says the flight was the
    # one asked for (the stack came up, the manifest, the profile) fails too,
    # or a pass would say nothing. Every other measurement is a note: printed
    # with the reference figure it is outside of, for diagnosis, and never a
    # reason to fail.
    errors: list[str] = []
    notes: list[str] = []
    validate_building_collisions(ros_log, errors)

    expected_vehicles = args.expected_vehicles
    if expected_vehicles <= 0:
        expected_vehicles = (
            4 if args.mission_type == "cooperative_traffic" else 1
        )
    require_count(
        "PX4 instances report Gazebo ready",
        px4_log,
        r"Gazebo world is ready",
        expected_vehicles,
        errors,
    )
    validate_mapping_pipeline(
        ros_log,
        args.lidar_profile,
        expected_memory,
        enable_lidar_debug,
        errors,
        misses_required=args.mission_type != "survey",
    )
    require(
        "production MPPI is ready",
        ros_log,
        r"Production MPPI ready:",
        errors,
    )
    require(
        "ESDF is available",
        ros_log,
        r"PRODUCTION_MPPI_ESDF(?:3D(?:_ONLINE)?)? .*revision=",
        errors,
    )
    validate_execution_chain(ros_log, errors)
    if args.runtime_manifest is not None:
        validate_runtime_manifest(
            args.runtime_manifest,
            args.observed_3d_route_volume_bounds_m,
            args.require_persistent_3d_acceptance,
            errors,
            expected_mission_type=args.mission_type,
            expected_lidar_profile=args.lidar_profile,
            expected_static_map=expected_static,
        )
    unreachable_goal_injected = False
    return_home_expected = False
    vehicle_intact_expected = False
    lidar_navigation = False
    inspection = False
    truth_occupancy_3d = ""
    overrides: dict = {}
    if args.runtime_manifest is not None:
        manifest = json.loads(args.runtime_manifest.read_text(encoding="utf-8"))
        manifest_mission = manifest.get("mission", {})
        unreachable_goal_injected = bool(
            manifest_mission.get("unreachable_goal_injected", False))
        truth_occupancy_3d = str(manifest_mission.get("truth_occupancy_3d", ""))
        overrides = manifest.get("effective_overrides", {})
        # Specification K63: a scenario that carries the proof of its start and goals is measured
        # again on the truth grid it was judged by (roadmap item 33's flights flew outside their worlds).
        scenario_path = str(manifest_mission.get("scenario", {}).get("path", ""))
        if scenario_path and truth_occupancy_3d:
            validate_scenario_inside(Path(__file__).resolve().parents[1] / scenario_path,
                                     Path(truth_occupancy_3d), errors)
        # Roadmap item 17: a scenario whose light fails or whose battery is
        # low at launch asks for the return as the goal-outside flight does.
        # A long flight under failures may end at B or, its light judged
        # unreliable, at the start (RETURN_HOME_ALLOWED); a short one under the
        # harshest asks only that the vehicle stay whole, landed or flying
        # (VEHICLE_INTACT_EXPECTED).
        return_home_allowed = (
            overrides.get("RETURN_HOME_ALLOWED", "false").lower() == "true")
        vehicle_intact_expected = (
            overrides.get("VEHICLE_INTACT_EXPECTED", "false").lower() == "true")
        return_home_expected = unreachable_goal_injected or (
            overrides.get("RETURN_HOME_EXPECTED", "false").lower() == "true") or (
            return_home_allowed and GOAL_GIVEN_UP_PATTERN.search(ros_log) is not None)
        lidar_navigation = overrides.get("NAVIGATION_SENSOR_PROFILE", "") == "lidar"
        # An inspection (roadmap item 47) is flown as the flight to a point's launch with the
        # mission's node in its inspection mode: the order comes in flight, from the station.
        inspection = overrides.get("INSPECTION_MISSION", "false").lower() == "true"
    if args.require_persistent_3d_acceptance:
        validate_persistent_3d_acceptance_metrics(ros_log, notes)
        # An injected flight flies out and back to a proof, not to a speed:
        # the mean speed is no requirement of it.
        # The survey's speed is a figure, not a gate (roadmap item 34: R3 is the flight to a goal's),
        # and so is an inspection's, which rests at every viewpoint.
        validate_mean_flight_speed(
            ros_log, notes if return_home_expected or vehicle_intact_expected
            or args.mission_type == "survey" or inspection else errors,
            overrides.get("NAVIGATION_SENSOR_PROFILE", "lidar"),
            args.runtime_manifest.parent / "gz_pose.csv",
            scenario_world_name(overrides.get("POINT_TO_POINT_SCENARIO_PATH", ""), errors),
            bool(overrides.get("GNSS_FAULTS", "")),
        )
        validate_controller_dynamics(
            args.runtime_manifest.parent, ros_log, notes,
            overrides.get("LOCALIZATION_PROFILE", "lidar_inertial"),
        )
    if args.runtime_manifest is not None:
        validate_resource_budget(args.runtime_manifest.parent, ros_log, notes)
        validate_localization_profile(args.runtime_manifest, ros_log, px4_log, errors,
                                      notes)
        # A vehicle that landed whole reached no goal to be judged at. A goal
        # in the void (roadmap item 31) is judged within the estimator's
        # published uncertainty plus the 2 m.
        validate_goal_reached_in_truth(
            args.runtime_manifest.parent / "gz_pose.csv", ros_log,
            notes if vehicle_intact_expected else errors,
            void_goal=Path(str(manifest_mission.get("scenario", {}).get("path", ""))).name
            in VOID_GOAL_SCENARIOS,
            faulted_signal=bool(overrides.get("GNSS_FAULTS", "")),
            # The open sky on the visual-inertial profile: no fix is read at all (R2).
            without_signal=overrides.get("LOCALIZATION_PROFILE", "") == "visual_inertial"
            and scenario_world_name(overrides.get("POINT_TO_POINT_SCENARIO_PATH", ""), [])
            in OPEN_SKY_WORLDS)
        # Dense smoke is never entered, whatever the flight was asked (R7).
        # (The overrides are the manifest's, read above: a flight checked
        # without the acceptance metrics, the held-out worlds' probe, crashed
        # here on a name bound only under them.)
        validate_no_entry_into_dense_smoke(args.runtime_manifest.parent / "gz_pose.csv",
                                           overrides, errors)
        # A heat source is kept at the standoff, whatever the flight was asked (K49).
        validate_standoff_from_heat_sources(args.runtime_manifest.parent / "gz_pose.csv",
                                            overrides, errors)
    require(
        "production offboard is ready",
        ros_log,
        r"Production MPPI offboard ready:",
        errors,
    )
    require_count(
        "vehicles are armed by production offboard",
        px4_log,
        r"Armed by external command",
        expected_vehicles,
        errors,
    )
    require_count(
        "vehicles take off under production MPPI",
        px4_log,
        r"Takeoff detected",
        expected_vehicles,
        errors,
    )

    if expected_static is True:
        require(
            "static map contributes to raw occupancy",
            ros_log,
            r"STATIC_WORLD_3D .*\.occupancy3d|"
            r"Published static world visualization:|use_static_map=true",
            errors,
        )
    elif expected_static is False and re.search(r"use_static_map=true", ros_log):
        errors.append("FAIL: static map is disabled")
    else:
        print("OK: static map source contract")

    if expected_static is False:
        if re.search(
            r"STATIC_WORLD_3D|STATIC_ESDF3D_READY|STATIC_ESDF_CACHE_READY",
            ros_log,
        ):
            errors.append("FAIL: no static occupancy, ESDF, or topology is loaded")
        else:
            print("OK: no static occupancy, ESDF, or topology is loaded")

    if args.require_observed_3d_route_volume_crossing:
        if expected_static is not False:
            errors.append(
                "FAIL: observed 3D route validation requires no-static 3D lidar"
            )
        else:
            validate_observed_3d_route_volume(
                ros_log,
                args.observed_3d_route_volume_bounds_m,
                notes,
            )
    crashed = re.search(r"CRASH_EVENT|cause=physical_collision", ros_log) is not None
    if crashed:
        errors.append("FAIL: crash was reported")
    else:
        print("OK: no crash was reported")

    mission_failed = re.search(r"MISSION_RESULT success=false", ros_log) is not None
    if args.mission_check and vehicle_intact_expected:
        outcome = re.search(r"MISSION_RESULT success=\w+ reason='(\w+)'", ros_log)
        if not crashed:
            print("OK: the vehicle is whole; the flight ended "
                  f"{outcome.group(1) if outcome else 'flying'}")
    elif args.mission_check and not args.allow_mission_failure:
        if return_home_expected:
            # The lidar carries no light: its return from a goal outside the
            # location is the proof's (roadmap item 19).
            # A scenario may name the triggers it allows (the smoke closing
            # the way is item 24's proof: topological alone).
            allowed = tuple(filter(None, overrides.get(
                "RETURN_TRIGGERS_ALLOWED", "").split(",")))
            validate_return_home(
                ros_log, True, errors,
                allowed if allowed else
                ("topological",) if unreachable_goal_injected and lidar_navigation
                else RETURN_TRIGGERS)
        if unreachable_goal_injected:
            if args.runtime_manifest is not None:
                validate_injected_goal_unreachable_in_truth(
                    Path(truth_occupancy_3d), ros_log, errors,
                    planner_flight_space_m(json.loads(
                        args.runtime_manifest.read_text(encoding="utf-8"))))
        elif args.mission_type == "survey":
            validate_survey(ros_log, errors, notes,
                            args.runtime_manifest.parent if args.runtime_manifest is not None else None,
                            truth_occupancy_3d, overrides, lidar_navigation)
        elif inspection:
            validate_inspection(ros_log, errors, notes)
        elif not return_home_expected:
            validate_return_home(ros_log, False, errors)
            require(
                "mission monitor verifies complete flight",
                ros_log,
                r"MISSION_RESULT success=true",
                errors,
            )
        if return_home_expected or args.mission_type == "survey" or inspection:
            pass
        elif args.mission_type == "cooperative_traffic":
            validate_cooperative_traffic(
                ros_log,
                expected_vehicles,
                expected_memory,
                errors,
                args.lidar_profile,
            )
        else:
            validate_point_to_point_waypoints(ros_log, errors)
        if return_home_expected or args.mission_type != "cooperative_traffic":
            validate_mission_landing(ros_log, errors)
    elif mission_failed:
        print("WARN: mission failure was allowed")

    if overrides.get("STEP_CONTROLLER", "off") == "on":
        px4_log = STEP_CONTROLLER_SENSORS_STALE.sub("", px4_log)
    if CRITICAL_PX4_PATTERN.search(px4_log):
        # With its position source gone the autopilot's own failsafe cannot
        # run its position tasks and says so; under the harshest failures
        # that is the expected end, not a simulator fault.
        (notes if vehicle_intact_expected else errors).append(
            "FAIL: PX4 log contains critical simulator errors")
    else:
        print("OK: no critical PX4 simulator errors found")

    for note in notes:
        print(note.replace("FAIL:", "NOTE:", 1))
    for error in errors:
        print(error, file=sys.stderr)
    return 0 if not errors else 1


if __name__ == "__main__":
    raise SystemExit(main())
