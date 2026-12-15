"""Stop when something is close in front (ultrasonic sensor)."""
from ..command import DriveCommand
from .base import Rule


class ObstacleStopRule(Rule):
    """Stops below ``stop_cm`` and drives on only above ``release_cm`` (hysteresis).

    Without a fresh distance reading the car stops too: self-driving must not run blind.
    The CarController additionally blocks forward driving near obstacles in every mode.
    """

    name = "obstacle_stop"

    def __init__(self, stop_cm, release_cm):
        self.stop_cm = stop_cm
        self.release_cm = release_cm
        self._blocked = False

    def reset(self):
        self._blocked = False

    def evaluate(self, world, now):
        if not world.ultrasonic_enabled:
            return None
        distance = world.front_distance_cm
        if distance is None:
            return DriveCommand.stop("No distance data -> stop")

        if distance < self.stop_cm:
            self._blocked = True
        elif distance > self.release_cm:
            self._blocked = False

        if self._blocked:
            return DriveCommand.stop(f"Obstacle {distance:.0f} cm ahead -> stop")
        return None
