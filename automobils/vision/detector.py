"""YOLOv8 object detection (runs on the PC, on the GPU if there is one)."""
from dataclasses import dataclass

import numpy as np

from .. import config
from .coco import TRAFFIC_LIGHT


@dataclass
class Detection:
    class_id: int
    class_name: str
    confidence: float
    box: tuple  # (x, y, w, h) in pixels

    @property
    def is_traffic_light(self):
        return self.class_name == TRAFFIC_LIGHT


def _best_device():
    import torch

    if torch.backends.mps.is_available():  # Apple GPU
        return "mps"
    return "cuda" if torch.cuda.is_available() else "cpu"


class YoloV8Detector:
    """Runs YOLOv8 and returns a list of detections per frame."""

    def __init__(self, model_path=config.YOLO_MODEL, input_size=config.YOLO_INPUT_SIZE,
                 confidence_min=config.CONFIDENCE_MIN, nms_threshold=config.NMS_THRESHOLD):
        from ultralytics import YOLO  # only installed on the PC, the Pi imports this package too

        self.device = _best_device()
        self.model = YOLO(str(model_path))
        self.input_size = input_size
        self.confidence_min = confidence_min
        self.nms_threshold = nms_threshold
        self.detect(np.zeros((480, 640, 3), np.uint8))  # the first run is slow, do it now

    def detect(self, frame):
        boxes = self.model.predict(frame, imgsz=self.input_size, conf=self.confidence_min,
                                   iou=self.nms_threshold, device=self.device,
                                   verbose=False)[0].boxes.cpu()
        return [
            Detection(int(cid), self.model.names[int(cid)], float(conf),
                      (int(x1), int(y1), int(x2 - x1), int(y2 - y1)))
            for (x1, y1, x2, y2), conf, cid in zip(boxes.xyxy.tolist(), boxes.conf, boxes.cls)
        ]
