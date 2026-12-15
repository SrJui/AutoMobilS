"""Tests the Pi <-> PC link over real HTTP with a simulated car (no hardware, no YOLO).

Run on the PC:  python3 -m unittest discover tests
"""
import logging
import sys
import threading
import time
import unittest
from pathlib import Path

import numpy as np
import requests
from werkzeug.serving import make_server

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from automobils import config
from automobils.autopilot import Autopilot, WorldState, default_rules
from automobils.control import CarController, DriveMode
from automobils.remote import RemoteCamera, RemoteCar
from automobils.vision import Detection, DetectionPipeline
from automobils.web import create_app, create_car_app

DEAD_URL = "http://127.0.0.1:9"  # nobody listens here: simulates a lost WLAN


class FakePwm:
    def __init__(self):
        self.pulses = {}

    def set_pulse_us(self, channel, microseconds):
        self.pulses[channel] = microseconds


class FakeCamera:
    """A new frame every 60 ms, like the webcam."""

    def read_with_id(self):
        return True, np.zeros((48, 64, 3), np.uint8), int(time.monotonic() / 0.06) * 0.06


class FakeDetector:
    detections = []

    def detect(self, frame):
        return self.detections


def wait_for(condition, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.01)
    return False


class LinkTest(unittest.TestCase):
    def setUp(self):
        logging.disable(logging.CRITICAL)
        self.pwm = FakePwm()
        self.controller = CarController(self.pwm)
        self.controller.start()
        self.server = make_server("127.0.0.1", 0, create_car_app(self.controller, FakeCamera()),
                                  threaded=True)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        self.car = RemoteCar(self.url)
        self.car.start()
        self.assertTrue(wait_for(lambda: self.car.connected))

    def tearDown(self):
        self.car.base_url = DEAD_URL
        self.server.shutdown()
        self.server.server_close()

    def motor(self):
        return self.pwm.pulses[config.DEFAULT_MOTOR_CHANNEL]

    def moving(self):
        return self.motor() != config.NEUTRAL_US

    def stopped(self):
        return not self.moving()

    def start_autopilot(self):
        """The same chain as in pc_main.py, with a fake detector."""
        self.camera = RemoteCamera(self.url)
        self.camera.start()
        self.detector = FakeDetector()
        pipeline = DetectionPipeline(self.camera, self.detector)
        pipeline.add_listener(self.car.set_vision_result)
        pipeline.start()
        Autopilot(self.car, lambda: WorldState(vision=pipeline.latest_result), default_rules()).start()
        self.assertTrue(wait_for(lambda: pipeline.latest_result is not None))
        self.car.set_mode(DriveMode.SELF_DRIVING)
        self.assertTrue(wait_for(self.moving))

    def test_manual_drive_and_heartbeat(self):
        self.car.drive(30, 0)
        self.assertTrue(self.moving())
        self.assertTrue(wait_for(self.stopped, 1.0))  # no further key heartbeat

    def test_late_or_unstamped_commands_are_rejected(self):
        late = {"X-Car-Time": repr(time.monotonic() - 1)}
        for headers in (late, {}, {"X-Car-Time": "nan"}):
            for path, body in (("/control", {"throttle": 30}), ("/drive_timed", {}),
                               ("/mode", {"mode": "self_driving"})):
                response = requests.post(self.url + path, json=body, headers=headers, timeout=2)
                self.assertEqual(response.status_code, 409, path)
        self.assertTrue(self.stopped())
        self.assertEqual(self.controller.mode, DriveMode.MANUAL)

    def test_autopilot_drives_and_stops_for_traffic_light(self):
        self.start_autopilot()
        self.detector.detections = [Detection(9, "traffic light", 0.9, (20, 10, 10, 30))]
        self.assertTrue(wait_for(self.stopped))
        self.assertTrue(wait_for(lambda: self.controller.state.traffic_light_detected))
        self.detector.detections = []
        self.assertTrue(wait_for(self.moving, 3.0))

    def test_lost_wlan_stops_and_ends_self_driving(self):
        self.start_autopilot()
        self.car.base_url = self.camera.url = DEAD_URL
        self.assertTrue(wait_for(self.stopped, 1.0))
        self.assertTrue(wait_for(lambda: self.controller.mode == DriveMode.MANUAL,
                                 config.LINK_LOST_S + 1))

    def test_frozen_camera_stops_the_car(self):
        self.start_autopilot()
        self.camera.url = DEAD_URL  # commands still arrive, but no new frames
        self.assertTrue(wait_for(self.stopped, 1.0))

    def test_lost_wlan_ends_timed_drive(self):
        self.car.start_timed_drive(speed=30, duration_s=10)
        self.assertTrue(wait_for(self.moving))
        time.sleep(1.0)
        self.assertTrue(self.moving())  # keeps going while connected
        self.car.base_url = DEAD_URL
        self.assertTrue(wait_for(self.stopped, 1.0))

    def test_emergency_stop_is_repeated_until_delivered(self):
        self.start_autopilot()
        self.car.base_url = DEAD_URL
        self.car.emergency_stop()
        self.assertRaises(RuntimeError, self.car.set_mode, DriveMode.SELF_DRIVING)
        self.car.base_url = self.url
        self.assertTrue(wait_for(lambda: self.controller.mode == DriveMode.MANUAL, 1.0))
        self.assertTrue(self.stopped())
        self.assertFalse(self.controller.is_locked_out())  # no lockout after self-driving

    def test_settings_survive_a_restart_of_the_pi(self):
        self.car.update_settings(max_speed=20)
        self.assertEqual(self.controller.state.max_speed, 20)
        with self.assertRaises(ValueError):
            self.car.update_settings(steering_channel=1, motor_channel=1)
        self.car.base_url = DEAD_URL
        self.assertTrue(wait_for(lambda: not self.car.connected))
        self.controller.state.max_speed = 40
        self.car.base_url = self.url
        self.assertTrue(wait_for(lambda: self.controller.state.max_speed == 20))

    def test_cockpit_routes(self):
        class Streamer:
            fps = 12.0

        client = create_app(self.car, Streamer()).test_client()
        self.assertEqual(client.get("/").status_code, 200)
        self.assertEqual(client.get("/status").json["video_fps"], 12.0)
        self.assertEqual(client.post("/mode", json={"mode": "nonsense"}).status_code, 400)
        self.assertEqual(client.post("/mode", json={"mode": "self_driving"}).status_code, 200)
        self.assertEqual(self.controller.mode, DriveMode.SELF_DRIVING)
        self.assertEqual(client.post("/drive_timed", json={}).status_code, 409)
        self.assertEqual(client.post("/stop").status_code, 200)
        self.assertEqual(self.controller.mode, DriveMode.MANUAL)


if __name__ == "__main__":
    unittest.main()
