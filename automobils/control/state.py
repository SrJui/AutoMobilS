"""Shared runtime state of the car."""
import time
from dataclasses import asdict, dataclass, field

from .. import config
from .modes import DriveMode


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


@dataclass
class CarState:
    # Vision
    traffic_light_detected: bool = False
    fps: float = 0.0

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
    last_heartbeat: float = field(default_factory=time.time)
    status_text: str = f"Ready (ESC armed at {config.NEUTRAL_US} µs)"

    def is_moving(self):
        return self.throttle_percent != 0 or self.steering_percent != 0

    def to_dict(self):
        data = asdict(self)
        data["mode"] = self.mode.value
        data["mode_label"] = self.mode.label
        return data
