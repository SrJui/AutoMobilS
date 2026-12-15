"""Everything the autopilot rules can look at in one tick."""
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class WorldState:
    vision: object                            # latest VisionResult, or None
    front_distance_cm: Optional[float] = None  # None = no fresh reading
    ultrasonic_enabled: bool = False
    # Add new sensor inputs here (rear distance, IMU heading, ...).
