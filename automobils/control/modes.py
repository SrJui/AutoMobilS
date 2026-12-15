"""Drive modes of the car."""
from enum import Enum


class DriveMode(str, Enum):
    MANUAL = "manual"              # WASD control from the web cockpit
    SELF_DRIVING = "self_driving"  # the autopilot decides throttle and steering

    @property
    def label(self):
        return {DriveMode.MANUAL: "Manual (WASD)", DriveMode.SELF_DRIVING: "Self-driving"}[self]
