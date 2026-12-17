# AutoMobilS

Camera-based RC car control, split over two computers connected by WLAN:

- **Raspberry Pi** (`main.py`): webcam, steering servo and ESC (PCA9685), ultrasonic sensor, mode
  buttons and all safety stops.
- **PC, Mac or Windows** (`pc_main.py`): YOLOv8 object detection (mainly traffic lights), the
  rule-based autopilot and the web cockpit with live video and WASD control.

## Start

Both computers need the same version of this repository and must be in the same WLAN (best: your
own 5 GHz router or hotspot; school and guest networks often block traffic between devices).

1. On the Pi: `python3 main.py`. `hostname -I` shows its IP address.
2. On the PC, once:
   ```bash
   python3 -m venv .venv
   .venv/bin/pip install -r requirements-pc.txt        # Windows: .venv\Scripts\pip
   ```
3. On the PC: `.venv/bin/python pc_main.py --pi <PI-IP>` (Windows: `.venv\Scripts\python`)
4. Open `http://localhost:8000`.

Run only one PC program per car. There is no password: anyone in the same WLAN can control the car.

## When the WLAN is slow or lost

The PC fetches the newest frame and sends commands stamped with the Pi's clock; the Pi decides:

- Commands based on a frame or status older than `COMMAND_MAX_AGE_S` (0.5 s) are rejected; late
  WASD or autopilot commands stop the car.
- No commands any more: the motor goes to neutral after 0.5 s. A timed drive ends as well.
- PC silent for `LINK_LOST_S` (3 s): self-driving is switched off and does not resume by itself.
- The PC repeats an emergency stop until the Pi has confirmed it.

**Check on the real car, wheels in the air:** drive, then switch off the PC's WLAN. The wheels must
stop. Do this before the first run on the ground.

## Drive modes

The cockpit and two push buttons on the car switch the mode (BCM numbering, each button wired between the pin and GND;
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
Recalibrate after changing the YOLO model.

## Ultrasonic sensor (obstacle stop)

The front ultrasonic sensor (MaxBotix XL-MaxSonar-EZ4, MB1240) is read by an Arduino Nano,
which is plugged into a USB port of the Pi and sends one `DIST:<cm>` line per reading
(~10 Hz, 115200 baud). Sketch: `arduino/ultrasonic_nano/ultrasonic_nano.ino`.

| Sensor pin | Connect to |
|---|---|
| 7 GND | Nano GND |
| 6 +5 | Nano 5V (sensor is powered by the Nano, which is powered by the Pi's USB) |
| 2 PW | Nano D2 |
| 4 RX | not connected (sensor then ranges continuously) |

Do **not** also feed the Nano's 5V pin from the car's supply while USB is plugged in (two 5 V
sources fighting each other). The only ground connection between Nano and Pi is the USB cable.

Whenever a fresh reading is below `OBSTACLE_STOP_CM`, driving forward is blocked in **every**
mode (manual, timed drive, self-driving). Reversing stays possible. Self-driving stops when there
is no fresh reading (Nano unplugged, sensor disconnected).

**Setup (once):**
1. Flash the sketch with the Arduino IDE (board "Arduino Nano"; for clones with a CH340 chip
   choose processor "ATmega328P (Old Bootloader)" if uploading fails). Check in the Serial
   Monitor (115200 baud) that `DIST:` lines arrive and change when you move your hand.
2. Install pyserial on the Pi: `sudo apt install python3-serial`.
3. Plug the Nano into the Pi. `ls /dev/serial/by-id/` should list it. With other USB serial
   devices connected, put that full path into `DISTANCE_SERIAL_PORT` in `config.py`
   (default `"auto"` takes the first one found).
4. Start `main.py`; the cockpit badge shows `Distance: <n> cm`.

The MB1240 cannot measure closer than ~20 cm (closer objects read ~20 cm), so keep
`OBSTACLE_STOP_CM` well above 20.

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
main.py                      Pi: wires camera, hardware, controller and the HTTP interface
pc_main.py                   PC: wires detection, autopilot and web cockpit
automobils/
  config.py                  All tunable constants (PWM, channels, buttons, autopilot, YOLO, ...)
  diagnostics.py             Logging, Pi power/temperature/memory monitor, freeze detection
  remote.py                  PC side of the link: RemoteCamera and RemoteCar (talk to the Pi)
  hardware/pwm.py            PCA9685 driver (RC pulses in µs, reset recovery) and the
                             non-blocking PwmOutputThread
  hardware/buttons.py        GPIO mode buttons (gpiozero)
  hardware/distance_link.py  Serial link to the Arduino Nano: distance parsing and filtering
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
  vision/detector.py         YOLOv8 detector returning Detection objects
  vision/result.py           VisionResult: detections + frame size + timestamp per frame
  vision/coco.py             Class names used by the rules
  vision/drawing.py          Bounding box / FPS overlays
  vision/pipeline.py         Detection loop + result listeners
  vision/streaming.py        MJPEG browser stream (own rate, overlays latest detections)
  web/app.py                 Flask routes of the cockpit and the shared commands
  web/car_api.py             Pi side of the link: frames, autopilot commands, late-command check
  web/templates/index.html   Cockpit page
  web/static/                Cockpit CSS and JavaScript
tools/uart_sniffer.py        Shows raw bytes on a serial port (debugging the sensor link)
arduino/ultrasonic_nano/     Arduino Nano sketch: reads the MB1240, sends DIST:<cm> over USB
tests/test_link.py           Link and safety tests with a simulated car (run on the PC)
```

The model file `yolov8n.pt` is expected in the project root (only used on the PC).

Tests, on the PC: `.venv/bin/python -m unittest discover tests`

## Dependencies

PC: see `requirements-pc.txt`.

Pi:

- Python 3.9+, NumPy, Flask, OpenCV (`cv2`)
- `adafruit-circuitpython-pca9685` and `adafruit-blinka` (for `board` / `busio`)
- `gpiozero` (preinstalled on Raspberry Pi OS)
- `pyserial` (`sudo apt install python3-serial`), only needed with the ultrasonic sensor enabled

## Performance tuning

The cockpit shows the video and the detection rate. Detection takes about 8 ms per frame on an M3
Pro, so the camera (`CAMERA_FPS`) and the WLAN set the pace. If the video FPS is low, reduce
`CAMERA_RESOLUTION` to `(320, 240)` in `config.py` on the Pi. On a PC without a GPU, reduce
`YOLO_INPUT_SIZE` (e.g. 416 or 320).
