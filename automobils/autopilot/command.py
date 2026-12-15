"""Drive commands proposed by autopilot rules."""
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class DriveCommand:
    """A (partial) driving decision.

    ``None`` means "no opinion": a lower-priority rule may fill that field in.
    ``disengage=True`` ends self-driving: the car stops and switches to manual control.
    """
    throttle: Optional[int] = None   # -100 .. +100 percent
    steering: Optional[int] = None   # -100 (left) .. +100 (right) percent
    reason: str = ""
    disengage: bool = False

    @classmethod
    def stop(cls, reason):
        return cls(throttle=0, reason=reason)

    @classmethod
    def give_up(cls, reason):
        return cls(throttle=0, steering=0, reason=reason, disengage=True)

    @property
    def is_complete(self):
        return self.throttle is not None and self.steering is not None
