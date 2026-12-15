"""Threaded webcam capture."""
import threading
import time

import cv2

from .. import config


class CameraStream:
    """Reads frames in a background thread so the newest frame is always available.

    ``frame_id`` increases with every new frame, so consumers can skip frames they already saw.
    """

    def __init__(self, src=config.CAMERA_INDEX, resolution=config.CAMERA_RESOLUTION,
                 fps=config.CAMERA_FPS):
        self.cap = cv2.VideoCapture(src)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, resolution[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, resolution[1])
        self.cap.set(cv2.CAP_PROP_FPS, fps)  # fewer frames = less decoding CPU taken from YOLO
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.ret, self.frame = self.cap.read()
        self.frame_id = 1 if self.ret else 0
        self.running = True
        threading.Thread(target=self._update, daemon=True, name="camera").start()

    def _update(self):
        while self.running:
            ret, frame = self.cap.read()
            if ret:
                self.ret, self.frame = ret, frame
                self.frame_id += 1
            else:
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
