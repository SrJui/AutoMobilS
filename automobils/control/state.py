"""Shared runtime state of the car."""
import time
from dataclasses import asdict, dataclass, field
from typing import Optional

from .. import config
from .modes import DriveMode


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


@dataclass
class CarState:
    # Vision
    traffic_light_detected: bool = False
    fps: float = 0.0

    # Distance sensor (front ultrasonic via Arduino Nano)
    front_distance_cm: Optional[float] = None
    front_distance_time: float = 0.0                  # time.time() of the last valid reading
    obstacle_blocked: bool = False                    # forward driving blocked by an obstacle

    # Settings
    auto_stop_at_traffic_light: bool = True
    steering_channel: int = config.DEFAULT_STEERING_CHANNEL
    motor_channel: int = config.DEFAULT_MOTOR_CHANNEL
    steering_center_us: int = config.NEUTRAL_US
    max_speed: int = config.DEFAULT_MAX_SPEED        # limit in %
    inverted: bool = config.DEFAULT_INVERTED          # True: forward = pulse < 1500 µs

    # Driving
    mode: DriveMode = DriveMode.MANUAL
    steering_percent: int = 0                         # -100 (left) .. +100 (right)
    throttle_percent: int = 0                         # -100 (reverse) .. +100 (forward)
    timed_drive_active: bool = False
    lockout_until: float = 0.0                        # emergency stop: ignore input until then
    last_heartbeat: float = field(default_factory=time.time)
    status_text: str = f"Ready (ESC armed at {config.NEUTRAL_US} µs)"

    def is_moving(self):
        return self.throttle_percent != 0 or self.steering_percent != 0

    def lockout_remaining(self, now=None):
        return max(0.0, self.lockout_until - (time.time() if now is None else now))

    def fresh_front_distance(self, now=None):
        """The front distance in cm, or None if there is no recent valid reading."""
        now = time.time() if now is None else now
        if self.front_distance_cm is None or now - self.front_distance_time > config.DISTANCE_MAX_AGE_S:
            return None
        return self.front_distance_cm

    def to_dict(self):
        now = time.time()
        data = asdict(self)
        data["mode"] = self.mode.value
        data["mode_label"] = self.mode.label
        data["lockout_remaining_s"] = round(self.lockout_remaining(now), 1)
        data["ultrasonic_enabled"] = config.ULTRASONIC_ENABLED
        data["front_distance_cm"] = self.fresh_front_distance(now)
        return data
