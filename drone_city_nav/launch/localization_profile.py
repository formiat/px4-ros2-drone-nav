#!/usr/bin/env python3
"""The localization profiles of the single-vehicle launch (docs/localization.md):
which estimator owns the autopilot's truth, and, on the hybrid of the cave and
the sky (roadmap item 39), the topic the visual-inertial estimator reads the
satellite fixes from with their trust measured."""

from __future__ import annotations

LOCALIZATION_PROFILES = (
    "gnss",
    "gnss_shadow",
    "lidar_inertial",
    "visual_inertial_shadow",
    "visual_inertial",
    "hybrid",
)


# The visual-inertial estimator's velocity of the body, which the
# lidar-inertial estimator takes along an axis its scans do not observe
# (specification K129).
BODY_VELOCITY_TOPIC = "/drone_city_nav/visual_inertial_odometry/body_velocity"
# The vehicle's magnetometer as the camera block's node relays it: the outside
# heading of the lidar-inertial estimator's registration (specification K133).
MAGNETIC_FIELD_TOPIC = "/magnetometer/magnetic_field"


def axis_source_overrides(navigation_sensors: str, cameras: str,
                          localization: str) -> tuple[dict, dict] | None:
    """The stereo pair as the source of an axis the lidar's scans do not
    observe (specification K129): on the lidar set with the camera block
    mounted and the lidar-inertial estimate, the visual-inertial estimator
    runs beside it, giving the autopilot nothing, and the lidar-inertial
    estimator reads its body velocity, and with it the magnetometer's field
    the block's node relays, its outside heading (specification K133). The
    two estimators' parameters, or None on every other set."""
    if (navigation_sensors, cameras, localization) != ("lidar", "stereo_tof",
                                                       "lidar_inertial"):
        return None
    return ({"publish_to_autopilot": False, "body_velocity_topic": BODY_VELOCITY_TOPIC},
            {"outside_velocity_topic": BODY_VELOCITY_TOPIC,
             "magnetic_field_topic": MAGNETIC_FIELD_TOPIC})


def validate_localization_profile(localization: str) -> str:
    if localization not in LOCALIZATION_PROFILES:
        raise ValueError(f"unsupported localization profile: {localization}")
    return localization


def visual_inertial_overrides(localization: str, gnss_topic: str,
                              map_registration: str = "", loop_closure: str = "") -> dict | None:
    """The visual-inertial estimator's parameters for the profile, None where
    the estimator does not run: beside GNSS and compared (the shadow), alone
    in the autopilot's place (visual_inertial), or alone with the satellite
    fixes read from gnss_topic (hybrid). map_registration "measure" has the
    estimator read its map registration without applying it (roadmap item 40);
    loop_closure "act", "measure" or "off" sets its loop closures (item 41)."""
    if localization not in ("visual_inertial_shadow", "visual_inertial", "hybrid"):
        return None
    overrides: dict = {"publish_to_autopilot": localization in ("visual_inertial", "hybrid")}
    if localization == "hybrid":
        if not gnss_topic.strip():
            raise ValueError("the hybrid localization profile needs gnss_topic")
        overrides["gnss_topic"] = gnss_topic.strip()
    if map_registration.strip():
        overrides["map_registration"] = map_registration.strip()
    if loop_closure.strip():
        overrides["loop_closure"] = loop_closure.strip()
    return overrides
