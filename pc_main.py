#!/usr/bin/env python3
"""PC side (Mac/Windows/Linux): YOLOv8 detection, autopilot and web cockpit.

Start main.py on the Pi, then here:  python3 pc_main.py --pi <PI-IP>   ->   http://localhost:8000
"""
import argparse
import logging
import socket

from automobils import config
from automobils.autopilot import Autopilot, WorldState, default_rules
from automobils.diagnostics import StallMonitor, setup_logging
from automobils.remote import RemoteCamera, RemoteCar
from automobils.vision import DetectionPipeline, MjpegStreamer, YoloV8Detector
from automobils.web import create_app

log = logging.getLogger("automobils.pc")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pi", default="raspberrypi.local", help="IP address or name of the Pi")
    args = parser.parse_args()
    setup_logging()

    try:
        address = socket.gethostbyname(args.pi)  # once: .local lookups can take seconds
    except OSError:
        parser.error(f"'{args.pi}' not found. Same WLAN? Try the IP: --pi 192.168.x.x "
                     "(shown by 'hostname -I' on the Pi)")
    base_url = f"http://{address}:{config.WEB_PORT}"

    log.info("Loading YOLOv8...")
    detector = YoloV8Detector()
    log.info("YOLOv8 runs on '%s'", detector.device)

    car = RemoteCar(base_url)
    car.start()
    camera = RemoteCamera(base_url)
    camera.start()

    pipeline = DetectionPipeline(camera, detector)
    pipeline.add_listener(car.set_vision_result)
    pipeline.start()

    streamer = MjpegStreamer(camera, lambda: pipeline.latest_result)
    streamer.start()

    def world():
        status = car.snapshot()
        return WorldState(
            vision=pipeline.latest_result,
            front_distance_cm=status["front_distance_cm"],
            ultrasonic_enabled=status["ultrasonic_enabled"],
        )

    Autopilot(car, world, default_rules()).start()
    StallMonitor().start()

    log.info("Car: %s", base_url)
    log.info("Cockpit running! Open http://localhost:%d", config.PC_WEB_PORT)
    create_app(car, streamer).run(host=config.WEB_HOST, port=config.PC_WEB_PORT, threaded=True,
                                  use_reloader=False)


if __name__ == "__main__":
    main()
