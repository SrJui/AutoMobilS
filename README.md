# AutoMobilS

Camera-based RC car control on a Raspberry Pi. A webcam streams video to the Pi, which runs
YOLO object detection (mainly traffic lights) and drives the car's steering servo and ESC
through a PCA9685 PWM board. A web cockpit shows the annotated video stream and allows
manual WASD control; a rule-based autopilot drives the car in self-driving mode.

## Start using all cores

```bash
OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4 python3 main.py
```

Then open `http://<PI-IP>:5000` in a browser.

## Drive modes

Two push buttons switch the mode (BCM numbering, each button wired between the pin and GND;
the internal pull-up is used):

| Button  | Mode                                                        |
|---------|-------------------------------------------------------------|
| GPIO 23 | **Manual**: WASD control from the web cockpit (default)    |
| GPIO 24 | **Self-driving**: the autopilot drives                      |

- Every mode change stops the car first.
- The emergency stop (button or Space in the cockpit) always returns to manual mode.
- In self-driving mode, WASD input and the timed drive are ignored.

### Self-driving

The autopilot runs a list of **rules** in priority order (`automobils/autopilot/rules/`).
Each rule sees the latest detection result and may propose a `DriveCommand`; fields it leaves
`None` can be filled by lower-priority rules. Current rules:

1. `TrafficLightStopRule`: stops while a traffic light is close, i.e. its box is at least
   `TRAFFIC_LIGHT_STOP_HEIGHT_RATIO` of the frame height. It keeps stopping for
   `TRAFFIC_LIGHT_RESUME_AFTER_S` after the light was last seen close, then drives on.
2. `CruiseRule`: drives straight ahead at `AUTOPILOT_CRUISE_SPEED` %.

If there are no fresh camera results (older than `AUTOPILOT_MAX_PERCEPTION_AGE_S`), or a rule
raises an error, the car stops.

**Adding a rule:** subclass `Rule`, implement `evaluate(vision, now)` and add an instance at
the right priority in `default_rules()`.

**Calibrating "close":** place the car where it should stop in front of the light and adjust
`TRAFFIC_LIGHT_STOP_HEIGHT_RATIO` in `config.py`; the status line shows the measured ratio.

## Project structure

```
main.py                      Entry point: wires hardware, vision, autopilot and web server
automobils/
  config.py                  All tunable constants (PWM, channels, buttons, autopilot, YOLO, ...)
  hardware/pwm.py            PCA9685 driver: sends RC pulses in µs
  hardware/buttons.py        GPIO mode buttons (gpiozero)
  control/modes.py           DriveMode enum (manual / self-driving)
  control/state.py           CarState dataclass (shared runtime state)
  control/controller.py      CarController: throttle/steering -> pulses, modes, emergency stop,
                             heartbeat watchdog, timed drive, manual traffic light brake
  autopilot/autopilot.py     Autopilot loop: vision -> rules -> merged drive command
  autopilot/command.py       DriveCommand (partial throttle/steering decision)
  autopilot/rules/           Rule base class, traffic light stop, cruise, default rule order
  vision/camera.py           Threaded webcam capture
  vision/detector.py         YOLOv4-tiny detector (OpenCV DNN) returning Detection objects
  vision/result.py           VisionResult: detections + frame size + timestamp per frame
  vision/coco.py             COCO class names
  vision/drawing.py          Bounding box / FPS overlays
  vision/pipeline.py         Detection loop + result listeners
  vision/streaming.py        MJPEG browser stream (own rate, overlays latest detections)
  web/app.py                 Flask routes
  web/templates/index.html   Cockpit page
  web/static/                Cockpit CSS and JavaScript
```

Model files (`yolov4-tiny.cfg`, `yolov4-tiny.weights`) are expected in the project root.

## Dependencies

- Python 3.9+, NumPy, Flask
- OpenCV **4.x** (`cv2`) with DNN module — OpenCV 5 removed `readNetFromDarknet`, which YOLOv4-tiny needs
- `adafruit-circuitpython-pca9685` and `adafruit-blinka` (for `board` / `busio`)
- `gpiozero` (preinstalled on Raspberry Pi OS)

## Performance tuning

The browser video and the object detection run independently: the video streams at up to
`STREAM_MAX_FPS` with the latest detection boxes drawn on top, while YOLO processes frames as
fast as the Pi allows (the cockpit shows both rates). Detection speed is mostly set by
`YOLO_INPUT_SIZE` in `config.py` (default 256; 224 or 192 are faster but detect small or
distant objects less reliably).
