"""Detection loop: camera -> YOLO -> annotated JPEG for the web stream."""
import threading
import time

import cv2

from .. import config
from .drawing import draw_detections, draw_fps


class DetectionPipeline:
    """Runs detection once per frame, no matter how many browsers watch the stream.

    ``on_result(traffic_light_detected, fps)`` is called after every processed frame.
    """

    def __init__(self, camera, detector, on_result=None):
        self.camera = camera
        self.detector = detector
        self.on_result = on_result
        self.latest_detections = []

        self._frame_cond = threading.Condition()
        self._latest_jpeg = None
        self._frame_number = 0

    def start(self):
        threading.Thread(target=self._loop, daemon=True, name="detection").start()

    def _loop(self):
        while True:
            start = time.time()
            ok, frame = self.camera.read()
            if not ok or frame is None:
                time.sleep(0.02)
                continue

            detections = self.detector.detect(frame)
            self.latest_detections = detections
            fps = 1.0 / max(time.time() - start, 1e-6)
            if self.on_result is not None:
                self.on_result(any(d.is_traffic_light for d in detections), fps)

            draw_detections(frame, detections)
            draw_fps(frame, fps)
            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), config.JPEG_QUALITY])
            if ok:
                with self._frame_cond:
                    self._latest_jpeg = buf.tobytes()
                    self._frame_number += 1
                    self._frame_cond.notify_all()

    def mjpeg_stream(self):
        """Generator yielding multipart MJPEG chunks of the newest annotated frames."""
        last = 0
        while True:
            with self._frame_cond:
                self._frame_cond.wait_for(lambda: self._frame_number != last, timeout=2.0)
                if self._frame_number == last:
                    continue
                last, jpeg = self._frame_number, self._latest_jpeg
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"
