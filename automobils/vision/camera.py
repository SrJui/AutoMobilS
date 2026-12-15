"""Threaded webcam capture."""
import threading
import time

import cv2

from .. import config


class CameraStream:
    """Reads frames in a background thread so the newest frame is always available."""

    def __init__(self, src=config.CAMERA_INDEX, resolution=config.CAMERA_RESOLUTION):
        self.cap = cv2.VideoCapture(src)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, resolution[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, resolution[1])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.ret, self.frame = self.cap.read()
        self.running = True
        threading.Thread(target=self._update, daemon=True, name="camera").start()

    def _update(self):
        while self.running:
            ret, frame = self.cap.read()
            if ret:
                self.ret, self.frame = ret, frame
            else:
                time.sleep(0.02)

    def read(self):
        frame = self.frame
        return self.ret, (frame.copy() if frame is not None else None)

    def stop(self):
        self.running = False
        self.cap.release()
