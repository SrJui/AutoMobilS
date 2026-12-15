"""PC side of the WLAN link: the car's camera and controller, reached over HTTP.

The safety stops run on the Pi. Every driving command carries the Pi's own clock value it is
based on (camera frame or last status), so the Pi can reject commands that arrive too late.
"""
import logging
import threading
import time

import cv2
import numpy as np
import requests

from . import config
from .control import CarState, DriveMode
from .diagnostics import beat

log = logging.getLogger("automobils.remote")


def _session():
    session = requests.Session()
    session.trust_env = False  # the car is on the local network, never go through a proxy
    return session


class RemoteCamera:
    """Always holds the newest camera frame of the car (same interface as CameraStream)."""

    def __init__(self, base_url):
        self.url = base_url + "/frame"
        self._session = _session()
        self._latest = (False, None, 0.0)

    def start(self):
        threading.Thread(target=self._loop, daemon=True, name="camera").start()

    def _loop(self):
        while True:
            beat("camera")
            try:
                # The Pi answers as soon as it has a newer frame, so no backlog can build up.
                response = self._session.get(self.url, params={"after": repr(self._latest[2])},
                                             timeout=config.FRAME_TIMEOUT_S)
                if response.status_code == 200:
                    frame = cv2.imdecode(np.frombuffer(response.content, np.uint8), cv2.IMREAD_COLOR)
                    if frame is not None:
                        self._latest = (True, frame, float(response.headers["X-Frame-Time"]))
                        continue
            except (requests.RequestException, KeyError, ValueError, cv2.error) as exc:
                log.debug("No frame: %r", exc)
            time.sleep(0.1)

    def read_with_id(self):
        """Return (ok, frame copy, frame_id); the id is the capture time on the Pi's clock."""
        ok, frame, frame_id = self._latest
        return ok, (frame.copy() if frame is not None else None), frame_id


class RemoteCar:
    """Stands in for CarController on the PC: forwards every command to the Pi."""

    def __init__(self, base_url):
        self.base_url = base_url
        self._session = _session()
        self._status = CarState().to_dict()
        self._status_at = None        # time.monotonic() of the last status from the car
        self._frame_time = 0.0        # Pi clock: frame the newest detections are based on
        self._settings = None
        self._resend_settings = False  # the Pi may have missed them or restarted with defaults
        self._stop_pending = False    # emergency stop not confirmed by the car yet
        self._stop_lock = threading.Lock()

    def start(self):
        threading.Thread(target=self._loop, daemon=True, name="car-status").start()

    @property
    def connected(self):
        return (self._status_at is not None
                and time.monotonic() - self._status_at < config.STATUS_MAX_AGE_S)

    @property
    def mode(self):
        return DriveMode(self._status["mode"]) if self.connected else DriveMode.MANUAL

    def _loop(self):
        was_connected = False
        while True:
            try:
                response = self._session.get(self.base_url + "/status",
                                             timeout=config.COMMAND_TIMEOUT_S)
                response.raise_for_status()
                self._status, self._status_at = response.json(), time.monotonic()
                if self._resend_settings and self._settings:
                    self._resend_settings = self._post("/settings", self._settings) is None
            except (requests.RequestException, ValueError) as exc:
                self._resend_settings = True
                log.debug("No status: %r", exc)
            connected = self.connected
            if connected != was_connected:
                log.warning("Car connected" if connected else "Connection to the car lost")
            was_connected = connected
            if self._stop_pending:
                self._send_stop()
            time.sleep(config.STATUS_INTERVAL_S)

    def _post(self, path, body=None, based_on=None):
        """Send a command; returns the response, or None if the car did not answer."""
        if based_on is None:
            based_on = self._status.get("car_time", 0.0)
        try:
            return self._session.post(self.base_url + path, json=body or {},
                                      headers={"X-Car-Time": repr(based_on)},
                                      timeout=config.COMMAND_TIMEOUT_S)
        except requests.RequestException as exc:
            log.warning("%s not delivered: %s", path, type(exc).__name__)
            return None

    def _command(self, path, body):
        """Like _post, but raises RuntimeError if the car did not accept the command."""
        if self._stop_pending:
            raise RuntimeError("Emergency stop not confirmed by the car yet")
        response = self._post(path, body)
        if response is None:
            raise RuntimeError("No connection to the car")
        if not response.ok:
            raise RuntimeError(_error(response))

    # ------------------------------------------------------------------
    # Same interface as CarController
    # ------------------------------------------------------------------
    def drive(self, throttle_percent, steering_percent):
        if not self._stop_pending:
            self._post("/control", {"throttle": throttle_percent, "steering": steering_percent})

    def autopilot_drive(self, throttle_percent, steering_percent, reason=""):
        if not self._stop_pending:
            self._post("/autopilot", {"throttle": throttle_percent, "steering": steering_percent,
                                      "reason": reason}, based_on=self._frame_time)

    def end_self_driving(self, reason):
        self._post("/end_self_driving", {"reason": reason})

    def set_mode(self, mode):
        self._command("/mode", {"mode": DriveMode(mode).value})

    def start_timed_drive(self, speed=None, duration_s=config.TIMED_DRIVE_DEFAULT_S):
        self._command("/drive_timed", {"speed": speed, "duration": duration_s})

    def emergency_stop(self):
        """Blocks all driving commands and repeats the stop until the car has confirmed it."""
        self._stop_pending = True
        self._send_stop()

    def _send_stop(self):
        # The lock avoids a second stop while the first is on its way: in manual mode that
        # would start the input lockout.
        with self._stop_lock:
            if self._stop_pending:
                response = self._post("/stop")
                if response is not None and response.ok:
                    self._stop_pending = False

    def update_settings(self, **settings):
        response = self._post("/settings", settings)
        if response is not None and response.status_code == 400:
            raise ValueError(_error(response))
        self._settings = settings
        if response is None:
            self._resend_settings = True

    def set_vision_result(self, result):
        self._frame_time = result.frame_id
        self._post("/vision", {"traffic_light_detected": result.traffic_light_detected,
                               "fps": result.fps})

    def snapshot(self):
        data = dict(self._status)
        if not self.connected:
            data["status_text"] = f"⚠️ No connection to the car ({self.base_url})"
            data["front_distance_cm"] = None
        if self._stop_pending:
            data["status_text"] = "🛑 EMERGENCY STOP not confirmed by the car yet, retrying..."
        return data


def _error(response):
    try:
        return response.json()["error"]
    except (ValueError, KeyError):
        return f"Car answered with HTTP {response.status_code}"
