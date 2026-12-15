"""Stop when a traffic light is close."""
from ...vision.coco import TRAFFIC_LIGHT
from ..command import DriveCommand
from .base import Rule


class TrafficLightStopRule(Rule):
    """Stops while a traffic light is close in front of the car.

    "Close" is estimated from the bounding box height relative to the frame height. The stop
    is held for ``resume_after_s`` after the light was last seen close, so single missed
    detections do not make the car lurch forward.
    """

    name = "traffic_light_stop"

    def __init__(self, stop_height_ratio, min_confidence, resume_after_s):
        self.stop_height_ratio = stop_height_ratio
        self.min_confidence = min_confidence
        self.resume_after_s = resume_after_s
        self._last_close_seen = None

    def reset(self):
        self._last_close_seen = None

    def evaluate(self, world, now):
        vision = world.vision
        lights = [d for d in vision.of_class(TRAFFIC_LIGHT) if d.confidence >= self.min_confidence]
        closest = max((vision.height_ratio(d) for d in lights), default=0.0)

        if closest >= self.stop_height_ratio:
            self._last_close_seen = now
            return DriveCommand.stop(f"Traffic light close ({closest:.0%} of frame) -> stop")

        if self._last_close_seen is not None and now - self._last_close_seen < self.resume_after_s:
            return DriveCommand.stop("Traffic light just seen -> holding stop")

        return None
