#!/usr/bin/env python3
"""inspection_stack_double.py [NX NY NZ [short]]: the stack round the inspection mission's node, played by one
process, for test_inspection_faces_process.py.

It stands where the obstacle memory, the autopilot, the mission monitor and the planner stand: a memory of a
wall two cells thick with both of its faces seen (the hall's side looks along -x, the far side along +x), the
vehicle's place on the hall's side, the operator's `inspect` of a box that holds both faces (with the face's
normal when one is given), and then, for every goal the node sends, the monitor's echo, the planner's route
length and the vehicle's arrival. A goal on the hall's side is reached at once; the way to one on the far side is
40 m by the route, and the vehicle does not move. With `short` the sensor is played too: scans whose returns
lie on the hall's face, and a vehicle that rests 0.4 m short of every goal near the wall the first time it is
sent there, as a planner rests a vehicle near a goal (specification K132). Printed: every command the node
sent, as `COMMAND text`; ends after the node's `home` or a minute.
"""
import math
import sys
import time

import rclpy
from drone_city_nav.msg import (LatestSensorObstacleScan, NavigationProgress, ObservedObstacleChunk3D,
                                RawObstacleSnapshot3D)
from geometry_msgs.msg import Point32
from px4_msgs.msg import VehicleLocalPosition
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

RESOLUTION_M = 0.25
SHAPE = (64, 48, 32)
WALL_X_M = (10.0, 10.5)
FAR_ROUTE_M = 40.0
SHORT_M = 0.4


def snapshot() -> RawObstacleSnapshot3D:
    """A memory observed whole: free, but for the wall."""
    message = RawObstacleSnapshot3D()
    message.producer_instance_id = 1
    message.obstacle_snapshot_revision = 1
    message.resolution_m = RESOLUTION_M
    message.width_cells, message.height_cells, message.depth_cells = SHAPE
    message.chunk_size_cells = 16
    for cz in range(SHAPE[2] // 16):
        for cy in range(SHAPE[1] // 16):
            for cx in range(SHAPE[0] // 16):
                chunk = ObservedObstacleChunk3D(x=cx, y=cy, z=cz)
                occupied = [0] * 64
                for x in range(16):
                    centre = (cx * 16 + x + 0.5) * RESOLUTION_M
                    if WALL_X_M[0] < centre < WALL_X_M[1]:
                        for bit in range(x, 4096, 16):
                            occupied[bit // 64] |= 1 << (bit % 64)
                chunk.observed_words = [0xFFFFFFFFFFFFFFFF] * 64
                chunk.occupied_words = occupied
                message.chunks.append(chunk)
    return message


def main() -> int:
    face = " ".join(sys.argv[1:4])
    short = sys.argv[4:5] == ["short"]
    rclpy.init()
    node = rclpy.create_node("inspection_stack_double")
    latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
    memory = node.create_publisher(RawObstacleSnapshot3D, "/drone_city_nav/raw_obstacle_snapshot_3d", latched)
    events = node.create_publisher(String, "/drone_city_nav/mission_events", 50)
    progress = node.create_publisher(NavigationProgress, "/drone_city_nav/mppi/navigation_progress", 1)
    place = node.create_publisher(
        VehicleLocalPosition, "/fmu/out/vehicle_local_position",
        QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT))
    scans = node.create_publisher(LatestSensorObstacleScan, "/drone_city_nav/latest_sensor_obstacle_scan",
                                  qos_profile_sensor_data)
    state = {"position": [4.0, 6.0, 4.0], "heading": 0.0, "goal": None, "taken_s": 0.0, "home": False,
             "started": False, "rested_short": set(), "scan": 0}

    def scan() -> None:
        """The hall's face as a narrow sensor at the vehicle returns it, a square metre straight ahead; the body's
        axes are the map's."""
        x, y, z = state["position"]
        message = LatestSensorObstacleScan()
        message.header.stamp = node.get_clock().now().to_msg()
        message.producer_instance_id = 1
        state["scan"] += 1
        message.sequence = state["scan"]
        message.frame_origin_map.x, message.frame_origin_map.y, message.frame_origin_map.z = x, y, z
        message.body_x_axis_map.x = message.body_y_axis_map.y = message.body_z_axis_map.z = 1.0
        message.hit_points_body_frd = [
            Point32(x=WALL_X_M[0] - x, y=0.02 * column - 0.5, z=0.02 * row - 0.5)
            for row in range(51) for column in range(51)]
        scans.publish(message)

    def on_command(message: String) -> None:
        print(f"COMMAND {message.data}", flush=True)
        events.publish(String(data=f"OPERATOR_COMMAND {message.data}"))
        if message.data == "home":
            state["home"] = True
        elif message.data.startswith("goal "):
            state["goal"] = [float(value) for value in message.data.split()[1:4]]
            state["taken_s"] = time.monotonic()

    node.create_subscription(
        String, "/drone_city_nav/operator_command", on_command,
        QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE,
                   durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
    memory.publish(snapshot())
    started_s = time.monotonic()

    def tick() -> None:
        now_s = time.monotonic()
        x, y, z = state["position"]
        local = VehicleLocalPosition()
        local.timestamp = int(now_s * 1.0e6)
        local.timestamp_sample = local.timestamp
        local.x, local.y, local.z = x, y, -z
        local.xy_valid = local.z_valid = local.v_xy_valid = local.v_z_valid = True
        local.heading = state["heading"]
        local.heading_good_for_control = True
        place.publish(local)
        if short:
            scan()
        # The operator's word, said once: a second one is another command to the mission, which ends it. Said
        # a second after the node is heard to listen, its memory and its place with it by then.
        if not state["started"] and events.get_subscription_count() > 0:
            state.setdefault("heard_s", now_s)
            if now_s - state["heard_s"] > 1.0:
                state["started"] = True
                # A vehicle that flies every viewpoint twice is given a third of the wall for its minute.
                box = "9.5 5 3 11 7 5" if short else "9.5 3 2 11 9 6"
                events.publish(String(data=f"OPERATOR_COMMAND inspect {box} 1.5 {face}".rstrip()))
        goal = state["goal"]
        if goal is None:
            return
        far = goal[0] > WALL_X_M[1]
        route_m = FAR_ROUTE_M if far else math.dist(goal, state["position"])
        progress.publish(NavigationProgress(route_remaining_m=route_m))
        if not far and now_s - state["taken_s"] > 0.3:
            if state["taken_s"] != state.get("arrived_s"):
                # The arrival, once for a goal taken: short of a goal near the wall the first time the vehicle is
                # sent to that place before it.
                state["arrived_s"] = state["taken_s"]
                state["position"] = list(goal)
                if short and goal[0] > WALL_X_M[0] - 2.0 and tuple(goal[1:]) not in state["rested_short"]:
                    state["rested_short"].add(tuple(goal[1:]))
                    state["position"][0] -= SHORT_M
            state["heading"] = 0.0 if goal[0] < WALL_X_M[0] else math.pi
            events.publish(String(data="SURVEY_GOAL_REACHED"))

    node.create_timer(0.1, tick)
    while rclpy.ok() and not state["home"] and time.monotonic() - started_s < 60.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f"END home={state['home']}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
