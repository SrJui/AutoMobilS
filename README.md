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
- The emergency stop (button or Space in the cockpit) stops the car and returns to manual mode.
  - Triggered while driving **manually**, all driving input (WASD, timed drive, mode buttons)
    is ignored for `EMERGENCY_LOCKOUT_S` (10 s). The stop button shows the countdown.
  - Triggered in **self-driving**, there is no lockout: manual control works immediately.
- In self-driving mode, WASD input and the timed drive are ignored.

### Self-driving

The autopilot runs a list of **rules** in priority order (`automobils/autopilot/rules/`).
Each rule sees the latest detection result and may propose a `DriveCommand`; fields it leaves
`None` can be filled by lower-priority rules. Current rules:

1. `ObstacleStopRule`: reacts when the front ultrasonic sensor reads below `OBSTACLE_STOP_CM`
   (40 cm). If the camera sees an object in front (box centre in the middle
   `OBSTACLE_CAMERA_CENTER_BAND` of the image), the car waits; once that object has been gone
   for `OBSTACLE_RESUME_AFTER_S` and the distance is above `OBSTACLE_RELEASE_CM` (45 cm), it
   drives on. If the camera recognises nothing (e.g. a wall), self-driving ends and the car
   switches to manual control (no lockout). Without fresh distance data it stops as well.
2. `TrafficLightStopRule`: stops while a traffic light is close, i.e. its box is at least
   `TRAFFIC_LIGHT_STOP_HEIGHT_RATIO` of the frame height. It keeps stopping for
   `TRAFFIC_LIGHT_RESUME_AFTER_S` after the light was last seen close, then drives on.
3. `CruiseRule`: drives straight ahead at `AUTOPILOT_CRUISE_SPEED` % (25 %).

If there are no fresh camera results (older than `AUTOPILOT_MAX_PERCEPTION_AGE_S`), or a rule
raises an error, the car stops. If the autopilot itself stops sending commands for
`AUTOPILOT_COMMAND_TIMEOUT_S`, the controller's watchdog sets the motor to neutral. A rule can
end self-driving with `DriveCommand.give_up(reason)`.

**Adding a rule:** subclass `Rule`, implement `evaluate(world, now)` (`world` is a
`WorldState` with the latest camera result and sensor values) and add an instance at
the right priority in `default_rules()`.

**Calibrating "close":** place the car where it should stop in front of the light and adjust
`TRAFFIC_LIGHT_STOP_HEIGHT_RATIO` in `config.py`; the status line shows the measured ratio.

## Ultrasonic sensor (obstacle stop)

The front ultrasonic sensor is connected to the STM32 (PA0/PA1). The STM32 sends its readings
to the Pi over UART: STM32 PB6/PB7 <-> Pi GPIO14/15 (`/dev/serial0`).

Whenever a fresh reading is below `OBSTACLE_STOP_CM`, driving forward is blocked in **every**
mode (manual, timed drive, self-driving). Reversing stays possible.

**Setup (once):**
1. Enable the UART on the Pi: `sudo raspi-config` -> Interface Options -> Serial Port ->
   login shell over serial: **No**, serial port hardware: **Yes**, then reboot.
2. Install pyserial: `sudo apt install python3-serial`.
3. Find out what the STM32 firmware sends (stop `main.py` first):
   `python3 tools/uart_sniffer.py` (add `--reset` to reset the STM32 via GPIO18 first).
4. Set `STM32_BAUD`, `FRONT_DISTANCE_REGEX` and `FRONT_DISTANCE_TO_CM` in `config.py` to match,
   then set `ULTRASONIC_ENABLED = True`. The cockpit shows the measured distance.

## Troubleshooting: freezes and stops at high speed

Full throttle made the program stop working, even with the wheels in the air, and in
self-driving the car got stuck driving forward with a frozen camera feed. Until the cause is
fixed, every throttle command is capped at `SPEED_LIMIT` (50 %) in `config.py`.

Since the motor barely draws current in the air, the likely cause is electrical: motor noise
or voltage dips disturbing the I2C bus, resetting the PCA9685 or the USB webcam, or browning
out the Pi. The program now detects and logs all of these:

- **Log file** `logs/automobils.log` (timestamps, survives reboots), `logs/crash.log` for hard
  crashes. Crashing background threads are logged with a traceback.
- **Pi power supply:** under-voltage / throttling flags (`vcgencmd get_throttled`) are logged
  and shown in the cockpit.
- **PCA9685:** failed I2C transfers are retried after re-initialising the chip; a chip reset
  (it then sleeps and outputs nothing) is detected within 0.5 s and frequency and all pulses
  are restored.
- **Camera:** if the webcam stops delivering frames it is reopened automatically.
- **No blocking I2C:** all PCA9685 traffic runs in its own thread (`PwmOutputThread`), so a
  hanging transfer cannot freeze mode switches, stops or the cockpit. All outputs are re-sent
  every 0.5 s, so a lost write is corrected.
- **Freeze detection:** every worker thread (camera, detection, video stream, autopilot,
  watchdog, PWM) reports a heartbeat. If one stalls, or the controller lock is blocked, the
  log says which one and where every thread is stuck. If the whole Python process freezes,
  the stacks are written to `logs/crash.log` after 5 s.
- **Memory** (the Pi 3B+ has 1 GB): available RAM, process size and swap are logged every
  minute; below `LOW_MEMORY_MB` the log and the cockpit warn.
- Every press of a GPIO mode button is logged.

Typical hardware fixes: power the Pi from its own supply (not the ESC's BEC / drive battery),
solder 100 nF capacitors across the motor terminals (and from each terminal to the motor
case), keep the I2C and servo wires short and away from the motor wires, and make sure all
grounds are connected.

## Project structure

```
main.py                      Entry point: wires hardware, vision, autopilot and web server
automobils/
  config.py                  All tunable constants (PWM, channels, buttons, autopilot, YOLO, ...)
  diagnostics.py             Logging, Pi power/temperature/memory monitor, freeze detection
  hardware/pwm.py            PCA9685 driver (RC pulses in µs, reset recovery) and the
                             non-blocking PwmOutputThread
  hardware/buttons.py        GPIO mode buttons (gpiozero)
  hardware/stm32.py          UART link to the STM32: distance parsing and filtering
  control/modes.py           DriveMode enum (manual / self-driving)
  control/state.py           CarState dataclass (shared runtime state)
  control/controller.py      CarController: throttle/steering -> pulses, modes, emergency stop,
                             heartbeat watchdog, timed drive, manual traffic light brake
  autopilot/autopilot.py     Autopilot loop: vision -> rules -> merged drive command
  autopilot/command.py       DriveCommand (partial throttle/steering decision)
  autopilot/world.py         WorldState: all inputs the rules see in one tick
  autopilot/rules/           Rule base class, obstacle stop, traffic light stop, cruise,
                             default rule order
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
tools/uart_sniffer.py        Shows what the STM32 sends over UART (to find its format)
```

Model files (`yolov4-tiny.cfg`, `yolov4-tiny.weights`) are expected in the project root.

## Dependencies

- Python 3.9+, NumPy, Flask
- OpenCV **4.x** (`cv2`) with DNN module — OpenCV 5 removed `readNetFromDarknet`, which YOLOv4-tiny needs
- `adafruit-circuitpython-pca9685` and `adafruit-blinka` (for `board` / `busio`)
- `gpiozero` (preinstalled on Raspberry Pi OS)
- `pyserial` (`sudo apt install python3-serial`), only needed with the ultrasonic sensor enabled

## Performance tuning

The browser video and the object detection run independently: the video streams at up to
`STREAM_MAX_FPS` with the latest detection boxes drawn on top, while YOLO processes frames as
fast as the Pi allows (the cockpit shows both rates). Detection speed is mostly set by
`YOLO_INPUT_SIZE` in `config.py` (default 256; 224 or 192 are faster but detect small or
distant objects less reliably).
