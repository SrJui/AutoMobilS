"""Stop when something is close in front (ultrasonic sensor), and let the camera decide
whether to wait for it or to give up."""
import logging

from ..command import DriveCommand
from .base import Rule

log = logging.getLogger("automobils.autopilot")


class ObstacleStopRule(Rule):
    """Reacts when the front ultrasonic distance drops below ``stop_cm``:

    - The camera sees an object in front (box centre in the middle ``center_band`` of the
      frame): the car waits. Once that object has been gone from the camera for
      ``resume_after_s`` and the distance is above ``release_cm``, it drives on.
    - The camera sees nothing it recognises (e.g. a wall): self-driving ends and the car
      switches to manual control.

    Without a fresh distance reading the car stops too: self-driving must not run blind.
    The CarController additionally blocks forward driving near obstacles in every mode.
    """

    name = "obstacle_stop"

    def __init__(self, stop_cm, release_cm, center_band, min_confidence, resume_after_s):
        self.stop_cm = stop_cm
        self.release_cm = release_cm
        self.center_band = center_band
        self.min_confidence = min_confidence
        self.resume_after_s = resume_after_s
        self.reset()

    def reset(self):
        self._waiting_for = None   # class name of the object we stopped for
        self._last_seen = 0.0

    def _object_in_front(self, vision, class_name=None):
        """The largest confident detection whose centre is in the middle of the frame."""
        if vision is None or not vision.frame_width:
            return None
        lo = (1 - self.center_band) / 2 * vision.frame_width
        hi = vision.frame_width - lo
        candidates = [
            d for d in vision.detections
            if d.confidence >= self.min_confidence
            and lo <= d.box[0] + d.box[2] / 2 <= hi
            and (class_name is None or d.class_name == class_name)
        ]
        return max(candidates, key=lambda d: d.box[2] * d.box[3], default=None)

    def evaluate(self, world, now):
        if not world.ultrasonic_enabled:
            return None
        distance = world.front_distance_cm
        if distance is None:
            return DriveCommand.stop("No distance data -> stop")

        if self._waiting_for is None:
            if distance >= self.stop_cm:
                return None
            obj = self._object_in_front(world.vision)
            if obj is None:
                return DriveCommand.give_up(f"Obstacle {distance:.0f} cm ahead, not recognised by camera")
            self._waiting_for, self._last_seen = obj.class_name, now
            log.info("Stopped for %s %.0f cm ahead, waiting until it is removed", obj.class_name, distance)
            return DriveCommand.stop(f"{obj.class_name} {distance:.0f} cm ahead -> waiting until removed")

        if self._object_in_front(world.vision, self._waiting_for) is not None:
            self._last_seen = now
        gone = now - self._last_seen >= self.resume_after_s
        if gone and distance > self.release_cm:
            log.info("%s removed, driving on", self._waiting_for)
            self._waiting_for = None
            return None
        return DriveCommand.stop(f"Waiting for {self._waiting_for} to be removed ({distance:.0f} cm)")
