"""HTTP interface of the car (Pi side), used by pc_main.py on the PC."""
import time

import cv2
from flask import Response, jsonify, request

from .. import config
from .app import create_app, json_body

_DRIVING = ("/control", "/autopilot", "/drive_timed", "/mode")


def _arrived_late():
    """True if the command is based on a camera frame / status that is too old (or on none)."""
    try:
        age = time.monotonic() - float(request.headers["X-Car-Time"])
    except (KeyError, ValueError):
        return True
    return not 0 <= age <= config.COMMAND_MAX_AGE_S


def create_car_app(controller, camera, health=None):
    """The shared control routes plus camera frames, autopilot commands and detections."""
    app = create_app(controller, health=health)

    @app.before_request
    def check_link():
        request.get_data()  # always read the body, also if the command is rejected
        controller.link_seen()
        if request.path in _DRIVING and _arrived_late():
            if request.path == "/control":
                controller.drive(0, 0)
            elif request.path == "/autopilot":
                controller.autopilot_drive(0, 0, "Data from the PC too old -> stop")
            return jsonify(ok=False, error="Command arrived too late (slow WLAN?)"), 409

    @app.route("/frame")
    def frame():
        """The newest frame as JPEG; waits until there is another one than ``after``."""
        after = request.args.get("after", type=float)
        deadline = time.monotonic() + config.FRAME_WAIT_S
        while time.monotonic() < deadline:
            ok, image, frame_id = camera.read_with_id()
            if ok and image is not None and frame_id != after:
                ok, buf = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), config.JPEG_QUALITY])
                if ok:
                    return Response(buf.tobytes(), mimetype="image/jpeg",
                                    headers={"X-Frame-Time": repr(frame_id)})
            time.sleep(0.005)
        return "", 204

    @app.route("/autopilot", methods=["POST"])
    def autopilot():
        data = json_body()
        controller.autopilot_drive(data.get("throttle", 0), data.get("steering", 0),
                                   str(data.get("reason", "")))
        return jsonify(ok=True)

    @app.route("/end_self_driving", methods=["POST"])
    def end_self_driving():
        controller.end_self_driving(str(json_body().get("reason", "")))
        return jsonify(ok=True)

    @app.route("/vision", methods=["POST"])
    def vision():
        data = json_body()
        controller.set_vision(bool(data.get("traffic_light_detected")), float(data.get("fps", 0)))
        return jsonify(ok=True)

    return app
