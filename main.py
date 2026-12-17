#!/usr/bin/env python3
"""Pi side of the RC car: camera, motor/steering, sensors, buttons and all safety stops.

Start:  python3 main.py, then pc_main.py on the PC (detection, autopilot, web cockpit).
Mode buttons: GPIO 23 = manual (WASD), GPIO 24 = self-driving.
"""
import logging
import time

import cv2

from automobils import config
from automobils.control import CarController, DriveMode
from automobils.diagnostics import StallMonitor, SystemHealth, setup_logging
from automobils.hardware import ModeButtons, PwmDriver, PwmOutputThread, SerialDistanceLink
from automobils.vision import CameraStream
from automobils.web import create_car_app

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

    camera = CameraStream()
    time.sleep(config.CAMERA_WARMUP_S)

    distance_link = None
    if config.ULTRASONIC_ENABLED:
        distance_link = SerialDistanceLink(on_front_distance=controller.set_front_distance)
        distance_link.start()
    else:
        log.info("Ultrasonic sensor disabled (config.ULTRASONIC_ENABLED = False)")

    buttons = ModeButtons(
        on_manual=lambda: controller.set_mode(DriveMode.MANUAL),
        on_self_driving=lambda: controller.set_mode(DriveMode.SELF_DRIVING),
    )

    app = create_car_app(controller, camera, health)
    log.info("Car ready on port %d. Now start on the PC: python3 pc_main.py --pi <PI-IP>",
             config.WEB_PORT)
    log.info("Mode buttons: GPIO %d = manual, GPIO %d = self-driving",
             config.BUTTON_MANUAL_PIN, config.BUTTON_SELF_DRIVING_PIN)
    log.info("Logs: %s", config.LOG_DIR / "automobils.log")
    try:
        app.run(host=config.WEB_HOST, port=config.WEB_PORT, threaded=True, use_reloader=False)
    finally:
        log.info("Shutting down")
        controller.emergency_stop(lockout_s=0)
        buttons.close()
        if distance_link is not None:
            distance_link.close()
        camera.stop()
        pwm.close()


if __name__ == "__main__":
    main()
