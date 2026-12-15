"""Autopilot rules, and the default rule set in priority order."""
from ... import config
from .base import Rule
from .cruise import CruiseRule
from .obstacle import ObstacleStopRule
from .traffic_light import TrafficLightStopRule


def default_rules():
    """Rules ordered from highest to lowest priority. Add new rules here."""
    return [
        ObstacleStopRule(stop_cm=config.OBSTACLE_STOP_CM, release_cm=config.OBSTACLE_RELEASE_CM),
        TrafficLightStopRule(
            stop_height_ratio=config.TRAFFIC_LIGHT_STOP_HEIGHT_RATIO,
            min_confidence=config.TRAFFIC_LIGHT_MIN_CONFIDENCE,
            resume_after_s=config.TRAFFIC_LIGHT_RESUME_AFTER_S,
        ),
        CruiseRule(speed=config.AUTOPILOT_CRUISE_SPEED),  # fallback: keep driving
    ]


__all__ = ["CruiseRule", "ObstacleStopRule", "Rule", "TrafficLightStopRule", "default_rules"]
