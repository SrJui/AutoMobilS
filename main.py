#!/usr/bin/env python3
"""RC car WASD cockpit: Flask web UI, PCA9685 control, YOLOv4-tiny traffic light detection.

Start:  python3 main.py   ->   http://<PI-IP>:5000
"""
import time

import cv2

from automobils import config
from automobils.control import CarController
from automobils.hardware import PwmDriver
from automobils.vision import CameraStream, DetectionPipeline, YoloV4TinyDetector
from automobils.web import create_app


def main():
    cv2.setUseOptimized(True)
    cv2.setNumThreads(config.OPENCV_THREADS)

    pwm = PwmDriver(config.PWM_FREQUENCY_HZ)
    controller = CarController(pwm)
    controller.start()  # arm the ESC at neutral, start the heartbeat watchdog

    print("[INIT] Loading YOLOv4-tiny...")
    detector = YoloV4TinyDetector()
    camera = CameraStream()
    time.sleep(config.CAMERA_WARMUP_S)

    pipeline = DetectionPipeline(camera, detector, on_result=controller.set_vision_result)
    pipeline.start()

    app = create_app(controller, pipeline)
    print(f"[READY] WASD RC cockpit running! Open http://<YOUR-PI-IP>:{config.WEB_PORT}")
    try:
        app.run(host=config.WEB_HOST, port=config.WEB_PORT, threaded=True, use_reloader=False)
    finally:
        controller.emergency_stop()
        camera.stop()
        pwm.close()


if __name__ == "__main__":
    main()
