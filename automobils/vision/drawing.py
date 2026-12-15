"""Overlay helpers for annotating video frames."""
import cv2

TRAFFIC_LIGHT_COLOR = (0, 0, 255)   # BGR red
OTHER_COLOR = (0, 255, 0)           # BGR green
FPS_COLOR = (255, 255, 0)


def draw_detections(frame, detections):
    for det in detections:
        x, y, w, h = det.box
        color = TRAFFIC_LIGHT_COLOR if det.is_traffic_light else OTHER_COLOR
        cv2.rectangle(frame, (x, y), (x + w, y + h), color, 2)
        cv2.putText(frame, f"{det.class_name} {int(det.confidence * 100)}%", (x, max(y - 5, 15)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)


def draw_fps(frame, fps, label="FPS"):
    cv2.putText(frame, f"{label}: {fps:.1f}", (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, FPS_COLOR, 2)
