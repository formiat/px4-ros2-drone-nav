#!/usr/bin/env python3
"""recording_view_relay.py behind|first-person [DISTANCE_M]: what RViz's turning view of a rendered recording needs
beside the bag.

A recording shows the world on the left and what the vehicle knows on the right. The Gazebo window's camera
follows the vehicle from behind, turning with it (the CameraTracking plugin), and publishes its pose on the
Gazebo topic `/gui/camera/pose`. RViz's view of the vehicle's obstacle memory turns as the world's half turns:
from behind the vehicle too (`rviz_recording_view.py behind`), or level along the vehicle's heading, from the
vehicle's place onward (`first-person`). Two things it takes from this relay:

- the frame `recording_follow`: at the place of `drone_follow` (the vehicle as the stack draws it), turned about
  the vertical to the heading of the Gazebo camera's line of sight. RViz has no view that takes a frame's whole
  orientation; its third-person follower takes the heading;
- the overlay's words (`evaluation_overlay.py`, specification K26). The flight laid them in the world for the
  debugging view's camera, which does not turn; the relay reads them as the bag plays them
  (`/evaluation/flight_markers_follow`) and publishes them on `/evaluation/markers_follow` locked to the frame,
  at the same places of the picture, on a plane before the view's camera (HUD_DEPTH_M, or just past the distance
  the view draws from), where no memory point stands between the camera and the words. The trails pass as they are, and the truth's sphere too, except in
  the first person, where it would stand in the view's own eye.

DISTANCE_M is the view's distance to the vehicle from behind (`rviz_recording_view.py`'s when not given). Evaluation only:
of the simulator nothing but its window's camera passes, and no node of the stack reads the frame.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import evaluation_overlay as overlay  # noqa: E402
import rviz_recording_view as views  # noqa: E402

CAMERA_TOPIC = "/gui/camera/pose"
VEHICLE_FRAME = "drone_follow"
HEADING_FRAME = views.BEHIND_FRAME
FLIGHT_WORDS_TOPIC = "/evaluation/flight_markers_follow"
WORDS_TOPIC = "/evaluation/markers_follow"
HUD_DEPTH_M = 1.0
# The width RViz gives a space in a marker's text whatever the text's height (that of a text 1 m high, measured
# in a picture); a text drawn smaller states its own, in the marker's scale.x.
RVIZ_SPACE_WIDTH_M = 0.6
# Where the overlay lays its first line, the mission's state, which every message carries
# (evaluation_overlay.py: the shares of the view's half extents, right and up).
FIRST_LINE_SHARES = (-0.5, 0.86)
VIEW_YAW_RAD = math.pi


def heading_rad(w: float, x: float, y: float, z: float) -> float:
    """The heading of the camera's line of sight (its X axis) about the vertical."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def camera_axes(yaw: float, pitch: float) -> tuple[tuple[float, float, float], ...]:
    """An Orbit camera's right, its up and the direction towards it (evaluation_overlay.py's)."""
    return ((-math.sin(yaw), math.cos(yaw), 0.0),
            (-math.cos(yaw) * math.sin(pitch), -math.sin(yaw) * math.sin(pitch), math.cos(pitch)),
            (math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch)))


def words_depth_m(near_m: float) -> float:
    """How far before the view's camera the words stand: before everything the view draws, so just past the
    distance it draws from, and HUD_DEPTH_M where it draws from its own place."""
    return max(HUD_DEPTH_M, near_m + 0.01)


def view_place(position: tuple[float, float, float], first_line: tuple[float, float, float],
               distance_m: float, pitch: float, up_m: float = 0.0, depth_m: float = HUD_DEPTH_M
               ) -> tuple[tuple[float, float, float], float]:
    """A point of the flight's overlay, given with the place of its first line in the same message, as the
    view's camera sees it at the same place of the picture (the camera `distance_m` from the point `up_m` over
    the vehicle, at `pitch`), on a plane `depth_m` before the camera: the point in the frame `recording_follow`
    and the scale of what is drawn there."""
    old_yaw, old_pitch, old_distance = overlay.VIEWS["follow"]
    old_axes = camera_axes(old_yaw, old_pitch)
    corner = overlay.corner_offset(old_yaw, old_pitch, old_distance, *FIRST_LINE_SHARES)
    # From the debugging view's camera, which stands old_distance from the vehicle towards itself.
    from_camera = tuple(p - f + c - old_distance * t
                        for p, f, c, t in zip(position, first_line, corner, old_axes[2]))
    scale = depth_m / old_distance
    new_axes = camera_axes(VIEW_YAW_RAD, pitch)
    placed = [distance_m * t for t in new_axes[2]]
    placed[2] += up_m
    for old_axis, new_axis in zip(old_axes, new_axes):
        along = sum(a * b for a, b in zip(from_camera, old_axis))
        placed = [p + scale * along * n for p, n in zip(placed, new_axis)]
    return (placed[0], placed[1], placed[2]), scale


def main() -> int:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node
    from tf2_ros import TransformBroadcaster
    from visualization_msgs.msg import Marker, MarkerArray

    view = sys.argv[1]
    distance_m, pitch, up_m, near_m = views.follower_geometry(view, *(
        [float(sys.argv[2])] if len(sys.argv) > 2 and not sys.argv[2].startswith("--") else []))
    depth_m = words_depth_m(near_m)
    rclpy.init(args=sys.argv)
    node = rclpy.create_node("recording_view_relay")
    broadcaster = TransformBroadcaster(node)
    words = node.create_publisher(MarkerArray, WORDS_TOPIC, 10)
    facing = overlay.facing(VIEW_YAW_RAD, pitch)
    latest = [None]

    def on_pose(pose: Pose) -> None:
        latest[0] = pose

    def on_words(message: MarkerArray) -> None:
        first = next((made for made in message.markers
                      if made.id == 0 and made.type == Marker.TEXT_VIEW_FACING and made.action == Marker.ADD),
                     None)
        if view == "first-person":
            message.markers = [made for made in message.markers if made.type != Marker.SPHERE]
        if first is not None:
            first_line = (first.pose.position.x, first.pose.position.y, first.pose.position.z)
            # The words and their backdrops are the overlay's only texts and boxes.
            for made in message.markers:
                if made.type not in (Marker.TEXT_VIEW_FACING, Marker.CUBE) or made.action != Marker.ADD:
                    continue
                place, scale = view_place(
                    (made.pose.position.x, made.pose.position.y, made.pose.position.z), first_line,
                    distance_m, pitch, up_m, depth_m)
                made.header.frame_id = HEADING_FRAME
                made.frame_locked = True
                made.pose.position.x, made.pose.position.y, made.pose.position.z = place
                made.scale.x *= scale
                made.scale.y *= scale
                made.scale.z *= scale
                if made.type == Marker.TEXT_VIEW_FACING:
                    made.scale.x = RVIZ_SPACE_WIDTH_M * scale
                else:
                    (made.pose.orientation.x, made.pose.orientation.y,
                     made.pose.orientation.z, made.pose.orientation.w) = facing
        words.publish(message)

    node.create_subscription(MarkerArray, FLIGHT_WORDS_TOPIC, on_words, 10)
    gazebo = Node()
    if not gazebo.subscribe(Pose, CAMERA_TOPIC, on_pose):
        print(f"RECORDING_VIEW none: no subscription to {CAMERA_TOPIC}", flush=True)
        return 1
    sent = [0]

    def publish() -> None:
        pose = latest[0]
        if pose is None:
            return
        yaw = heading_rad(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
        message = TransformStamped()
        message.header.stamp = node.get_clock().now().to_msg()
        message.header.frame_id = VEHICLE_FRAME
        message.child_frame_id = HEADING_FRAME
        message.transform.rotation.w = math.cos(yaw / 2.0)
        message.transform.rotation.z = math.sin(yaw / 2.0)
        broadcaster.sendTransform(message)
        sent[0] += 1
        if sent[0] % 300 == 1:
            print(f"RECORDING_VIEW sent {sent[0]}: heading {math.degrees(yaw):.1f} deg", flush=True)

    # The timer runs on the wall clock: the frame is sent whether or not the simulation's clock moves.
    node.create_timer(1.0 / 30.0, publish, clock=rclpy.clock.Clock())
    print(f"RECORDING_VIEW relaying {CAMERA_TOPIC} as {VEHICLE_FRAME} -> {HEADING_FRAME}, "
          f"the view {view}, {distance_m:g} m from the vehicle", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
