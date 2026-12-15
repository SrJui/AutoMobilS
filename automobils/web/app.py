"""HTTP routes of the WASD cockpit."""
from flask import Flask, Response, jsonify, render_template, request

from .. import config


def json_body():
    return request.get_json(silent=True) or {}


def create_app(controller, streamer=None, health=None):
    """Build the Flask app around a CarController (or RemoteCar on the PC).

    The cockpit page needs a ``streamer``; without one (on the Pi) there are only the commands.
    """
    app = Flask(__name__)

    if streamer is not None:
        @app.route("/")
        def index():
            return render_template("index.html", cfg=config)

        @app.route("/video_feed")
        def video_feed():
            return Response(streamer.mjpeg_stream(),
                            mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/control", methods=["POST"])
    def control():
        data = json_body()
        controller.drive(data.get("throttle", 0), data.get("steering", 0))
        return jsonify(ok=True)

    @app.route("/settings", methods=["POST"])
    def settings():
        data = json_body()
        try:
            controller.update_settings(
                steering_channel=data.get("steering_channel"),
                motor_channel=data.get("motor_channel"),
                steering_center_us=data.get("steering_center_us"),
                max_speed=data.get("max_speed"),
                inverted=data.get("inverted"),
                auto_stop_at_traffic_light=data.get("auto_stop_at_traffic_light"),
            )
        except ValueError as exc:
            return jsonify(ok=False, error=str(exc)), 400
        return jsonify(ok=True)

    @app.route("/drive_timed", methods=["POST"])
    def drive_timed():
        data = json_body()
        try:
            controller.start_timed_drive(
                speed=data.get("speed"),
                duration_s=data.get("duration", config.TIMED_DRIVE_DEFAULT_S),
            )
        except RuntimeError as exc:
            return jsonify(ok=False, error=str(exc)), 409
        return jsonify(ok=True)

    @app.route("/mode", methods=["POST"])
    def mode():
        try:
            controller.set_mode(json_body().get("mode"))
        except ValueError as exc:
            return jsonify(ok=False, error=str(exc)), 400
        except RuntimeError as exc:
            return jsonify(ok=False, error=str(exc)), 409
        return jsonify(ok=True)

    @app.route("/stop", methods=["POST"])
    def stop():
        controller.emergency_stop()
        return jsonify(ok=True)

    @app.route("/status")
    def status():
        data = controller.snapshot()
        if streamer is not None:
            data["video_fps"] = streamer.fps
        if health is not None:  # on the PC the car's status already contains it
            data["health"] = health.snapshot()
        return jsonify(data)

    return app
