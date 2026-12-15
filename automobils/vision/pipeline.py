"""Detection loop: camera -> YOLO -> VisionResult for consumers + annotated JPEG for the web stream."""
import threading
import time

import cv2

from .. import config
from .drawing import draw_detections, draw_fps
from .result import VisionResult


class DetectionPipeline:
    """Runs detection once per frame, no matter how many browsers watch the stream.

    Every listener registered with ``add_listener`` is called with the new VisionResult after
    each processed frame; ``latest_result`` always holds the newest one (or None).
    """

    def __init__(self, camera, detector):
        self.camera = camera
        self.detector = detector
        self.latest_result = None
        self._listeners = []

        self._frame_cond = threading.Condition()
        self._latest_jpeg = None
        self._frame_number = 0

    def add_listener(self, callback):
        self._listeners.append(callback)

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
            now = time.time()
            fps = 1.0 / max(now - start, 1e-6)
            height, width = frame.shape[:2]
            result = VisionResult(detections, width, height, now, fps)
            self.latest_result = result
            for listener in self._listeners:
                try:
                    listener(result)
                except Exception as exc:  # one faulty consumer must not kill the camera loop
                    print(f"[VISION] listener error: {exc!r}")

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
