#!/usr/bin/env python3
"""RC car: Flask web cockpit, PCA9685 control, YOLOv4-tiny detection and a rule-based autopilot.

Start:  python3 main.py   ->   http://<PI-IP>:5000
Mode buttons: GPIO 23 = manual (WASD), GPIO 24 = self-driving.
"""
import logging
import time

import cv2

from automobils import config
from automobils.autopilot import Autopilot, WorldState, default_rules
from automobils.control import CarController, DriveMode
from automobils.diagnostics import StallMonitor, SystemHealth, setup_logging
from automobils.hardware import ModeButtons, PwmDriver, PwmOutputThread, Stm32Link
from automobils.vision import CameraStream, DetectionPipeline, MjpegStreamer, YoloV4TinyDetector
from automobils.web import create_app

log = logging.getLogger("automobils.main")


def main():
    setup_logging()
    health = SystemHealth()
    health.start()

    cv2.setUseOptimized(True)
    cv2.setNumThreads(config.OPENCV_THREADS)

    # All I2C traffic runs in its own thread, so a hanging transfer cannot freeze the controller.
    pwm = PwmOutputThread(PwmDriver(config.PWM_FREQUENCY_HZ))
    pwm.start()
    controller = CarController(pwm)
    controller.start()  # arm the ESC at neutral, start the heartbeat watchdog
    StallMonitor(locks={"controller": controller.lock}).start()

    log.info("Loading YOLOv4-tiny...")
    detector = YoloV4TinyDetector()
    camera = CameraStream()
    time.sleep(config.CAMERA_WARMUP_S)

    pipeline = DetectionPipeline(camera, detector)
    pipeline.add_listener(controller.set_vision_result)
    pipeline.start()

    streamer = MjpegStreamer(camera, lambda: pipeline.latest_result)
    streamer.start()

    stm32 = None
    if config.ULTRASONIC_ENABLED:
        stm32 = Stm32Link(on_front_distance=controller.set_front_distance)
        stm32.start()
    else:
        log.info("Ultrasonic sensor disabled (config.ULTRASONIC_ENABLED = False)")

    def world():
        return WorldState(
            vision=pipeline.latest_result,
            front_distance_cm=controller.state.fresh_front_distance(),
            ultrasonic_enabled=config.ULTRASONIC_ENABLED,
        )

    autopilot = Autopilot(controller, world, default_rules())
    autopilot.start()

    buttons = ModeButtons(
        on_manual=lambda: controller.set_mode(DriveMode.MANUAL),
        on_self_driving=lambda: controller.set_mode(DriveMode.SELF_DRIVING),
    )

    app = create_app(controller, streamer, health)
    log.info("RC cockpit running! Open http://<YOUR-PI-IP>:%d", config.WEB_PORT)
    log.info("Mode buttons: GPIO %d = manual, GPIO %d = self-driving",
             config.BUTTON_MANUAL_PIN, config.BUTTON_SELF_DRIVING_PIN)
    log.info("Logs: %s", config.LOG_DIR / "automobils.log")
    try:
        app.run(host=config.WEB_HOST, port=config.WEB_PORT, threaded=True, use_reloader=False)
    finally:
        log.info("Shutting down")
        controller.emergency_stop(lockout_s=0)
        buttons.close()
        if stm32 is not None:
            stm32.close()
        camera.stop()
        pwm.close()


if __name__ == "__main__":
    main()
