"""Camera capture and object detection."""
from .camera import CameraStream
from .detector import Detection, YoloV4TinyDetector
from .pipeline import DetectionPipeline

__all__ = ["CameraStream", "Detection", "DetectionPipeline", "YoloV4TinyDetector"]
