"""What the vision pipeline hands to its consumers after each frame."""
from dataclasses import dataclass, field


@dataclass(frozen=True)
class VisionResult:
    detections: list = field(default_factory=list)   # list[Detection]
    frame_width: int = 0
    frame_height: int = 0
    timestamp: float = 0.0                           # time.time() when the frame was processed
    fps: float = 0.0
    frame_id: float = 0.0                            # capture time on the Pi's clock

    def of_class(self, class_name):
        return [d for d in self.detections if d.class_name == class_name]

    @property
    def traffic_light_detected(self):
        return any(d.is_traffic_light for d in self.detections)

    def height_ratio(self, detection):
        """Box height relative to the frame height (a simple distance proxy)."""
        return detection.box[3] / self.frame_height if self.frame_height else 0.0
