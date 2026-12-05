#!/usr/bin/env python3
"""The navigation sensor profiles: what the vehicle carries and whose
observability the speed law and the gaze answer to. The stereo pair with the
two time-of-flight sensors (roadmap item 14) is the default; the 3D lidar
remains available on request."""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sensor_extrinsics import (  # noqa: E402 (the launch directory is the package)
    camera_parameters,
    lidar_parameters,
    load as load_extrinsics,
    vision_memory_parameters,
)

# The sensor set's mounts, their single source (config/sensor_extrinsics.yaml):
# the lidar's for its memory and its estimator.
EXTRINSICS = load_extrinsics()
LIDAR_PARAMETERS = lidar_parameters(EXTRINSICS)

CAMERA_PROFILES = ("none", "stereo_tof")
NAVIGATION_SENSOR_PROFILES = ("lidar", "stereo_tof")


def lidar_barometer_bridge(world_name, model_name):
    """The vehicle's barometer bridged on the lidar profile for the lidar-inertial
    estimator's height (specification K45): the Gazebo topic's contract for
    ros_gz_bridge and its remap to /barometer/air_pressure. With cameras the
    image source relays it instead (gazebo_air_pressure_topic above)."""
    gz_topic = (f"/world/{world_name}/model/{model_name}/link/base_link/sensor/"
                "air_pressure_sensor/air_pressure")
    return (f"{gz_topic}@sensor_msgs/msg/FluidPressure[gz.msgs.FluidPressure",
            f"{gz_topic}:=/barometer/air_pressure")


DEFAULT_CAMERA_PROFILE = "stereo_tof"
# Roadmap item 18 stage 1: the topics the smoke model's relay republishes
# every sensor on (simulation_smoke_sensor_node), the drivers' input then.
SMOKE_TOPIC_SUFFIX = "/smoke"
DEFAULT_NAVIGATION_SENSOR_PROFILE = "stereo_tof"

# What the stereo profile guarantees to see, measured in roadmap item 14 and
# again with the pair's noise in roadmap item 29 (specification K7, r1476): the
# pair recovers depth it can stand behind out to 5.2 m (disparity error 0.68 px
# at p90, a quarter-metre voxel) inside 60 degrees either side of the heading
# and 52.4 degrees above and below the horizon (120 degrees on a 4:3 imager);
# each time-of-flight sensor sees 2.8 m inside 22.5 degrees of the vertical. A
# motion the vehicle does not face answers to what memory has observed along
# it; a faced motion between the two fields is held to the unobserved speed. A
# vertical approach keeps 1.0 m: the body's half height (0.35 m), the vertical
# estimate error, a voxel and the tracking error, where the 2.0 m of a
# horizontal one is sized by the 0.82 m envelope.
# A climb or a descent with no heading to face surveys the walls it passes at
# 1.5 rad/s: the pair's 120 degree field leaves 240 degrees to sweep, 2.8 s at
# that rate, 2.8 m of climb at the 1 m/s the cone admits, inside the 3.9 m of
# wall the pair's vertical half-angle covers 1.5 m away. Measured before it on
# the camera flights r607 and r600 (8f6d248f, f0d64d86): one or two of eight
# heading sectors faced per half metre of a 12 m shaft, then 20 s of probing
# exits at the top through 39 routes; the estimator stayed healthy through
# the 1988 degrees the vehicle turned there (tracked features p50 170).
STEREO_TOF_OBSERVABILITY = {
    "guaranteed_lidar_detection_range_m": 5.2,
    "forward_detection_vertical_half_angle_deg": 52.4,
    "forward_detection_horizontal_half_angle_deg": 60.0,
    "vertical_detection_range_m": 2.8,
    "vertical_detection_cone_half_angle_deg": 22.5,
    "vertical_sensor_braking_physical_margin_m": 1.0,
    "unobserved_motion_speed_mps": 1.0,
    "gaze_follows_motion": True,
    "gaze_survey_yaw_rate_radps": 1.5,
    # The rays the depth node would publish if every pixel it samples matched:
    # a 1280 x 960 pair sampled every fourth pixel both ways. The share the
    # frame actually matched is what the braking contract reads as the range
    # the frame stands behind (roadmap item 17 stage 0).
    "sensor_expected_beam_count": (1280 // 4) * (960 // 4),
}

# The profile the stereo set's planner plans with on every world
# (specification V3): the one it has flown since 2026-09, not the airframe's
# 15 m/s, 5 m/s^2, 3 m/s^2 and 18 m/s^3 of the configuration. Its speed is its
# sensor's, 2.6 m/s at the pair's 5.2 m, and the ceiling is no speed it flies
# but a scale the planner builds its routes at. Flown under the ceiling of
# 15 m/s, whatever the accelerations, its way to Urban's goal was under 510 m
# in none of thirteen flights (511 to 639 m, and 1067 in one that wandered)
# against eleven of thirteen under 6.5 and 10 (442 to 510 m), a mission took
# 380 s at the median against 339, and its estimate ended 1.6 m off at the
# mean against 0.9; three of the thirteen acknowledged the goal over 2 m away
# (R2) against one of thirteen (r4109, r4113 to r4115, r4122 to r4124, r4127
# to r4132 against r4032 to r4036, r4095 to r4099, r4133 to r4135). Which of
# the planner's uses of the ceiling lengthens the way is not found; two
# flights under it on the code of 2026-11-20 flew the short way (r4047,
# r4048). The accelerations and the jerk are kept with it: at the airframe's
# the contract admits the pair 2.7 to 2.9 m/s at the same 5.2 m (2.6), and no
# flight told what that costs apart from the set's own spread. The offboard's
# blind brake follows (city_nav.launch.py); the environment's overrides win.
STEREO_TOF_PROFILE = {
    "cruise_speed_mps": 6.5,
    "absolute_speed_limit_mps": 10.0,
    "maximum_horizontal_acceleration_mps2": 4.0,
    "maximum_vertical_acceleration_mps2": 1.4,
    "maximum_control_jerk_mps3": 12.0,
}

# What a planner that navigates by the lidar does not read: the pair's own
# readings of its frame (the light's headroom, the silent patch, the void, the
# carried light's output). With the camera set mounted beside the lidar (the
# open sky's full set: the lidar for the obstacles, the pair for the estimate)
# the depth node publishes them, and they bounded the lidar's range by the
# pair's lamp (r3253). An empty topic is not subscribed.
# And what the lidar set carries on every world (roadmap item 45). The latest
# scan answers within 0.3 s: its age at a tick is 0.11 to 0.13 s at p50 and
# 0.21 s at most, under a roof and on the open sky alike (r4037, r3955, r4045,
# r3946); the pair's 0.6 s capped the open sky's rollouts at 9.9 m/s under a
# law that admitted 11.3 (r3259). The distance field's window (20 m either
# way) is recentred while 17 m of it still lie ahead: at 12 m of margin a
# tight place on the route entered the field 12 m ahead of a vehicle that
# needs 18 m to stop from 12 m/s. Under a sky its newest scan saw open (K88)
# the lidar promises to detect obstacles of 0.75 m and more to its whole
# 35 m (K75: crowns and buildings, three voxels, which two beams a degree
# apart straddle to 43 m; what is thinner is seen from the voxel's 14 m and
# passed over by the leg's margin, K76); under a roof the contract's own
# 14 m and the voxel stand, as the configuration states them. The leg over
# everything the memory holds, five metres over the highest obstacle seen
# (K76), is the route the sensors admit the cruise on, with no search between
# the legs (a search from nothing for a goal 500 m away held the vehicle 25
# to 38 s at every goal, r3259). It is first taken only where the memory
# has looked up from the route's start and seen the way to the leg's level
# free, so its margin is the lidar set's on every world: under a roof the
# body's sweep cleared the leg wherever the memory had not seen the roof yet
# (the replay of r2918 with the margin set and no such rule: 95 of the
# planner's 622 updates were the leg).
LIDAR_OBSERVABILITY = {
    "light_headroom_topic": "",
    "silent_range_topic": "",
    "void_range_topic": "",
    "carried_light_output_topic": "",
    "latest_sensor_obstacle_maximum_age_ms": 300.0,
    "no_static_3d_esdf_horizontal_recenter_margin_m": 17.0,
    "open_sky_lidar_detection_range_m": 35.0,
    "guaranteed_obstacle_size_m": 0.75,
    "persistent_planner_overflight_margin_m": 5.0,
}

# What the lidar's memory carries on every world (specification K88): the cone
# about the vertical its scans read the sky in, 10 degrees, and the obstacle
# the lidar promises to see under a sky a scan saw open (K75: 0.75 m, three
# voxels, which two beams a degree apart straddle to 43 m). A scan that saw
# the sky open is placed as far as a heading of one standard deviation lands
# a hit within two such obstacles of its surface, the lidar's whole 35 m; a
# scan taken under a roof to the voxel's 19 m. By the truth no sample of
# 14 460 under a roof reads open at any cone from 10 to 60 degrees, and the
# open sky reads open throughout at 10: at 15 to 30 the park's crowns stand
# in the cone over the takeoff (tools/sky_above.py; r4037, r4033, r3955,
# r4045, r3946). The pair's memory, whose returns are hits alone, reads no
# sky. And the cone of clear sight a frame reports along the travel (K85):
# 6 degrees hold a body and the promised obstacle (1.3 m) about a straight
# route from 12.4 m out, where the memory's own seen still stands; the
# planner reads it no farther than the tick's promise reaches.
LIDAR_MEMORY = {
    "sky_cone_half_angle_rad": 0.175,
    "guaranteed_obstacle_size_m": 0.75,
    "latest_scan_clear_sight_half_angle_rad": 0.105,
}

# What makes an obstacle memory a vision memory: the returns of the depth node,
# each a ray of its own, from the left camera on the nose mount (body
# forward-right-down). Two hits make a voxel occupied, not one: a matcher's
# outliers beside depth edges do not repeat from frame to frame the way a
# surface does (r481: 4.6 percent of the vision-occupied voxels had no lidar
# voxel within two and 3 percent of those were truly occupied; with two hits
# 0.7 percent, r483).
VISION_MEMORY_OVERRIDES = {
    "lidar_3d_hit_only_returns": True,
    "lidar_surface_interpolation_enabled": False,
    "lidar_3d_minimum_range_m": 0.3,
    # The returns arrive at the left camera (config/sensor_extrinsics.yaml).
    **vision_memory_parameters(EXTRINSICS),
    "hit_weight": 2,
    # The pair's range errs by voxels: its free rays end at a surface the
    # memory holds (r3212: free voxels carved under a floor held occupied, the
    # survey's frontier a sheet of them).
    "free_rays_end_at_surfaces": True,
}


# The localization profile a flight flies when none is asked for: the
# estimator the navigation sensors feed, and never GNSS.
DEFAULT_LOCALIZATION_PROFILES = {
    "stereo_tof": "visual_inertial",
    "lidar": "lidar_inertial",
}


# Specification K102: the open sky's full set flies on the lidar what the lidar
# admits (13 to 14.6 m/s on the leg) while its position is the stereo
# estimator's with the satellite signal (the hybrid profile). Without the
# signal that estimate stands on the pair alone, and holds its scale at the
# speed the pair's own range admits (K95: 0.34 percent of the path at the
# median at 1.52 to 1.62 m/s), not at the leg's (13 to 15 percent: 19.4 m in
# ten seconds, r4827; of ten flights with the signal lost for 90 s two lost
# the vehicle and one met an object). While the signal is not trusted the
# estimator publishes the pair's range, and the lidar's planner reads it as
# its bound on the heading, the one topic of the pair's four it reads.
UNAIDED_RANGE_TOPIC = "/drone_city_nav/visual_inertial_odometry/unaided_range"


def unaided_range_bound(navigation_sensor_profile: str, localization: str):
    """The estimator's and the planner's parameters of K102's bound, or None
    where the planner's own sensor is the pair (its contract is that range
    already) or the estimator reads no satellite signal."""
    if navigation_sensor_profile != "lidar" or localization != "hybrid":
        return None
    return (
        {"unaided_range_topic": UNAIDED_RANGE_TOPIC,
         "unaided_range_m": STEREO_TOF_OBSERVABILITY["guaranteed_lidar_detection_range_m"]},
        {"silent_range_topic": UNAIDED_RANGE_TOPIC},
    )


def validate_sensor_profiles(camera_profile: str, navigation_sensor_profile: str):
    """Return the two profiles, normalized; the stereo navigation profile needs
    the camera set mounted."""
    cameras = camera_profile.strip().lower()
    navigation = navigation_sensor_profile.strip().lower()
    if cameras not in CAMERA_PROFILES:
        raise ValueError(
            f"camera profile must be one of {', '.join(CAMERA_PROFILES)}, "
            f"got '{camera_profile}'"
        )
    if navigation not in NAVIGATION_SENSOR_PROFILES:
        raise ValueError(
            "navigation sensor profile must be one of "
            f"{', '.join(NAVIGATION_SENSOR_PROFILES)}, got "
            f"'{navigation_sensor_profile}'"
        )
    if navigation == "stereo_tof" and cameras != "stereo_tof":
        raise ValueError(
            "navigation_sensor_profile=stereo_tof requires camera_profile=stereo_tof"
        )
    return cameras, navigation


def stereo_tof_topics(
    world_name: str,
    model_name: str,
    vehicle_prefix: str = "",
    image_topic_suffix: str = "",
    tof_topic_suffix: str = "",
    magnetometer_topic_suffix: str = "",
):
    """How one vehicle's camera set reaches its depth node: (bridge arguments,
    bridge remaps, parameters of the `gazebo_stereo_depth_node` process). Only
    the two time-of-flight clouds cross the ROS-Gazebo bridge; the pair's
    images are taken from Gazebo inside the depth node's process, because the
    bridge of two 1280 x 960 streams stalled the simulator. The returns topic
    is the vision memory's input. A suffix names the topics an evaluation relay
    republishes the images on, the camera driver's input then; another the
    time-of-flight clouds' (the smoke of roadmap item 18 stage 1)."""
    sensor_prefix = (
        f"/world/{world_name}/model/{model_name}/link/stereo_tof_link/sensor"
    )
    bridge_arguments = []
    remappings = []
    # The pair, the ring and the left camera in the body (config/sensor_extrinsics.yaml).
    depth_parameters = {"returns_topic": f"{vehicle_prefix}/stereo_depth/points",
                        **camera_parameters(EXTRINSICS)}
    for side in ("left", "right"):
        depth_parameters[f"{side}_gazebo_image_topic"] = (
            f"{sensor_prefix}/stereo_{side}/image{image_topic_suffix}"
        )
        depth_parameters[f"{side}_image_topic"] = (
            f"{vehicle_prefix}/stereo/{side}/image"
        )
    # The vehicle's barometer, relayed by the same process for the camera
    # estimator's hold through a dark stretch (roadmap item 17 stage 5).
    depth_parameters["gazebo_air_pressure_topic"] = (
        f"/world/{world_name}/model/{model_name}/link/base_link/sensor/"
        "air_pressure_sensor/air_pressure"
    )
    depth_parameters["air_pressure_topic"] = f"{vehicle_prefix}/barometer/air_pressure"
    # The vehicle's magnetometer, relayed for the camera estimator's heading
    # (roadmap item 39 stage 3, item 40).
    depth_parameters["gazebo_magnetometer_topic"] = (
        f"/world/{world_name}/model/{model_name}/link/base_link/sensor/"
        f"magnetometer_sensor/magnetometer{magnetometer_topic_suffix}"
    )
    depth_parameters["magnetic_field_topic"] = f"{vehicle_prefix}/magnetometer/magnetic_field"
    # The thermal core (roadmap item 32), relayed as the pair is; the smoke
    # model leaves it untouched (K39), so it has no relay suffix.
    depth_parameters["thermal_gazebo_image_topic"] = f"{sensor_prefix}/thermal/image"
    depth_parameters["thermal_image_topic"] = f"{vehicle_prefix}/thermal/image"
    for side in ("up", "down", "front", "back", "left", "right"):
        gz_topic = f"{sensor_prefix}/tof_{side}/scan/points{tof_topic_suffix}"
        ros_topic = f"{vehicle_prefix}/tof/{side}/points"
        bridge_arguments.append(
            f"{gz_topic}@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked"
        )
        remappings.extend(["-r", f"{gz_topic}:={ros_topic}"])
        depth_parameters[f"tof_{side}_topic"] = ros_topic
    return bridge_arguments, remappings, depth_parameters
