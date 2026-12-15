"""Threaded webcam capture."""
import logging
import threading
import time

import cv2

from .. import config
from ..diagnostics import beat

log = logging.getLogger("automobils.camera")

_BACKENDS = {"v4l2": cv2.CAP_V4L2, "any": cv2.CAP_ANY}


def _open_capture(src, backend_name):
    backend = _BACKENDS.get(backend_name, cv2.CAP_ANY)
    if backend != cv2.CAP_ANY:
        cap = cv2.VideoCapture(src, backend)
        if cap.isOpened():
            return cap
        cap.release()
        log.warning("Backend '%s' could not open camera %s, using OpenCV default", backend_name, src)
    return cv2.VideoCapture(src)


class CameraStream:
    """Reads frames in a background thread so the newest frame is always available.

    ``frame_id`` increases with every new frame, so consumers can skip frames they already saw.
    If the camera stops delivering frames (e.g. the USB webcam dropped out on a voltage dip),
    it is reopened automatically.
    """

    def __init__(self, src=config.CAMERA_INDEX, resolution=config.CAMERA_RESOLUTION,
                 fps=config.CAMERA_FPS, backend=config.CAMERA_BACKEND):
        self._src, self._resolution, self._fps, self._backend = src, resolution, fps, backend
        self.reopen_count = 0
        self.cap = self._open()
        self.ret, self.frame = self.cap.read()
        log.info("%s: %dx%d @ %.0f fps, first frame %s", self.cap.getBackendName(),
                 self.cap.get(cv2.CAP_PROP_FRAME_WIDTH), self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT),
                 self.cap.get(cv2.CAP_PROP_FPS), "OK" if self.ret else "FAILED")
        self.frame_id = 1 if self.ret else 0
        self.running = True
        threading.Thread(target=self._update, daemon=True, name="camera").start()

    def _open(self):
        cap = _open_capture(self._src, self._backend)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._resolution[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._resolution[1])
        cap.set(cv2.CAP_PROP_FPS, self._fps)  # fewer frames = less decoding CPU taken from YOLO
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def _update(self):
        fails = 0
        while self.running:
            beat("camera")
            try:
                ret, frame = self.cap.read()
            except cv2.error as exc:
                log.warning("Camera read error: %r", exc)
                ret, frame = False, None
            if ret:
                if fails >= config.CAMERA_REOPEN_AFTER_FAILS:
                    log.info("Camera delivers frames again")
                fails = 0
                self.ret, self.frame = ret, frame
                self.frame_id += 1
                continue

            fails += 1
            if fails == config.CAMERA_REOPEN_AFTER_FAILS:
                log.error("Camera stopped delivering frames (USB dropout / power?) - reopening")
            if fails >= config.CAMERA_REOPEN_AFTER_FAILS and fails % config.CAMERA_REOPEN_AFTER_FAILS == 0:
                self.reopen_count += 1
                self.cap.release()
                time.sleep(0.5)
                self.cap = self._open()
            time.sleep(0.02)

    def read(self):
        return self.read_with_id()[:2]

    def read_with_id(self):
        """Return (ok, frame copy, frame_id)."""
        frame, frame_id = self.frame, self.frame_id
        return self.ret, (frame.copy() if frame is not None else None), frame_id

    def stop(self):
        self.running = False
        self.cap.release()
