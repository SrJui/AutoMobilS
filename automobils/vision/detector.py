"""YOLOv4-tiny object detection via OpenCV DNN."""
from dataclasses import dataclass

import cv2
import numpy as np

from .. import config
from .coco import COCO_CLASSES, TRAFFIC_LIGHT


@dataclass
class Detection:
    class_id: int
    class_name: str
    confidence: float
    box: tuple  # (x, y, w, h) in pixels

    @property
    def is_traffic_light(self):
        return self.class_name == TRAFFIC_LIGHT


class YoloV4TinyDetector:
    """Runs YOLOv4-tiny (Darknet format) on the CPU and returns a list of detections."""

    def __init__(self, cfg_path=config.YOLO_CFG, weights_path=config.YOLO_WEIGHTS,
                 input_size=config.YOLO_INPUT_SIZE, confidence_min=config.CONFIDENCE_MIN,
                 nms_threshold=config.NMS_THRESHOLD, class_names=COCO_CLASSES):
        self.net = cv2.dnn.readNetFromDarknet(str(cfg_path), str(weights_path))
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        layer_names = self.net.getLayerNames()
        self.output_layers = [layer_names[i - 1] for i in self.net.getUnconnectedOutLayers().flatten()]
        self.input_size = input_size
        self.confidence_min = confidence_min
        self.nms_threshold = nms_threshold
        self.class_names = class_names

    def detect(self, frame):
        height, width = frame.shape[:2]
        blob = cv2.dnn.blobFromImage(frame, 1 / 255.0, self.input_size, swapRB=True, crop=False)
        self.net.setInput(blob)
        outputs = self.net.forward(self.output_layers)

        boxes, scores, class_ids = [], [], []
        for out in outputs:
            confidence = np.max(out[:, 5:], axis=1)
            mask = confidence >= self.confidence_min
            hits = out[mask]
            for det, score, cid in zip(hits, confidence[mask], np.argmax(hits[:, 5:], axis=1)):
                w, h = int(det[2] * width), int(det[3] * height)
                boxes.append([int(det[0] * width - w / 2), int(det[1] * height - h / 2), w, h])
                scores.append(float(score))
                class_ids.append(int(cid))

        indices = cv2.dnn.NMSBoxes(boxes, scores, self.confidence_min, self.nms_threshold)
        return [
            Detection(class_ids[i], self.class_names[class_ids[i]], scores[i], tuple(boxes[i]))
            for i in np.array(indices).flatten()
        ]
