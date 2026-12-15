"""MJPEG video stream for the web cockpit, independent of the detection rate."""
import threading
import time

import cv2

from .. import config
from ..diagnostics import beat
from .drawing import draw_detections, draw_fps


class MjpegStreamer:
    """Encodes the newest camera frame, overlaid with the latest detections, as MJPEG.

    Runs at up to ``max_fps`` while at least one browser is watching and idles otherwise, so
    it takes as little CPU from the detector as possible. The boxes come from the most recent
    detection and may lag slightly behind the live picture.
    """

    def __init__(self, camera, get_vision, max_fps=config.STREAM_MAX_FPS,
                 jpeg_quality=config.JPEG_QUALITY):
        self.camera = camera
        self.get_vision = get_vision
        self.period_s = 1.0 / max_fps
        self.jpeg_quality = jpeg_quality
        self.fps = 0.0

        self._viewers = 0
        self._viewers_lock = threading.Lock()
        self._frame_cond = threading.Condition()
        self._latest_jpeg = None
        self._frame_number = 0

    def start(self):
        threading.Thread(target=self._loop, daemon=True, name="mjpeg").start()

    def _loop(self):
        last_frame_id = None
        last_time = time.time()
        while True:
            beat("mjpeg")
            if self._viewers == 0:
                self.fps = 0.0
                time.sleep(0.1)
                continue

            ok, frame, frame_id = self.camera.read_with_id()
            if not ok or frame is None or frame_id == last_frame_id:
                time.sleep(0.005)
                continue
            last_frame_id = frame_id

            vision = self.get_vision()
            if vision is not None:
                draw_detections(frame, vision.detections)
                draw_fps(frame, vision.fps, label="Det FPS")
            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if ok:
                with self._frame_cond:
                    self._latest_jpeg = buf.tobytes()
                    self._frame_number += 1
                    self._frame_cond.notify_all()

            now = time.time()
            self.fps = round(0.8 * self.fps + 0.2 / max(now - last_time, 1e-6), 1)
            last_time = now
            time.sleep(max(0.0, self.period_s - (time.time() - now)))

    def mjpeg_stream(self):
        """Generator yielding multipart MJPEG chunks; one generator per connected browser."""
        with self._viewers_lock:
            self._viewers += 1
        try:
            last = 0
            while True:
                with self._frame_cond:
                    self._frame_cond.wait_for(lambda: self._frame_number != last, timeout=2.0)
                    if self._frame_number == last:
                        continue
                    last, jpeg = self._frame_number, self._latest_jpeg
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"
        finally:
            with self._viewers_lock:
                self._viewers -= 1
