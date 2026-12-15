"""Detection loop: camera -> YOLO -> VisionResult for consumers (autopilot, controller)."""
import logging
import threading
import time

from ..diagnostics import beat
from .result import VisionResult

log = logging.getLogger("automobils.vision")


class DetectionPipeline:
    """Runs detection on the newest camera frame as fast as the detector allows.

    Every listener registered with ``add_listener`` is called with the new VisionResult after
    each processed frame; ``latest_result`` always holds the newest one (or None).
    The video stream for the browser is handled separately by MjpegStreamer, so it is not
    limited to the detection rate.
    """

    def __init__(self, camera, detector):
        self.camera = camera
        self.detector = detector
        self.latest_result = None
        self._listeners = []

    def add_listener(self, callback):
        self._listeners.append(callback)

    def start(self):
        threading.Thread(target=self._loop, daemon=True, name="detection").start()

    def _loop(self):
        last_frame_id = None
        while True:
            beat("detection")
            start = time.time()
            ok, frame, frame_id = self.camera.read_with_id()
            if not ok or frame is None or frame_id == last_frame_id:
                time.sleep(0.005)
                continue
            last_frame_id = frame_id

            detections = self.detector.detect(frame)
            now = time.time()
            fps = 1.0 / max(now - start, 1e-6)
            height, width = frame.shape[:2]
            result = VisionResult(detections, width, height, now, fps, frame_id)
            self.latest_result = result
            for listener in self._listeners:
                try:
                    listener(result)
                except Exception as exc:  # one faulty consumer must not kill the detection loop
                    log.exception("Vision listener error: %r", exc)
