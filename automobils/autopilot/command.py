"""Drive commands proposed by autopilot rules."""
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class DriveCommand:
    """A (partial) driving decision.

    ``None`` means "no opinion": a lower-priority rule may fill that field in.
    """
    throttle: Optional[int] = None   # -100 .. +100 percent
    steering: Optional[int] = None   # -100 (left) .. +100 (right) percent
    reason: str = ""

    @classmethod
    def stop(cls, reason):
        return cls(throttle=0, reason=reason)

    @property
    def is_complete(self):
        return self.throttle is not None and self.steering is not None
