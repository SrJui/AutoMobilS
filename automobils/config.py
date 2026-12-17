"""Central configuration for the RC car: PWM timing, vision and web server settings."""
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent

# ==========================================
# PWM / ACTUATORS (PCA9685)
# ==========================================
PWM_FREQUENCY_HZ = 50                  # standard for RC servos & ESCs
PWM_PERIOD_US = 1_000_000 / PWM_FREQUENCY_HZ
NEUTRAL_US = 1500                      # ESC neutral / servo center
PULSE_MIN_US = 1000
PULSE_MAX_US = 2000

STEERING_RANGE_US = 350                # max travel left/right of center
STEERING_DIRECTION = -1                # -1: D (right) lowers the pulse; +1: D raises it
STEERING_CENTER_MIN_US = 1100
STEERING_CENTER_MAX_US = 1900
MOTOR_RANGE_US = 500

DEFAULT_STEERING_CHANNEL = 0
DEFAULT_MOTOR_CHANNEL = 1
MAX_PCA_CHANNEL = 15

DEFAULT_MAX_SPEED = 40                 # percent
MIN_MAX_SPEED = 15                     # lowest selectable speed limit, percent
# Hard upper limit for any throttle command, in every mode. Full throttle crashed the program
# (see README "Troubleshooting"); keep this until the cause is fixed.
SPEED_LIMIT = 50                       # percent
DEFAULT_INVERTED = True                # True: forward = pulse < 1500 µs

HEARTBEAT_TIMEOUT_S = 0.5              # stop WASD driving if the browser goes silent this long
SERVO_IDLE_AFTER_S = 0.5               # switch off the steering signal so the servo does not hum
WATCHDOG_INTERVAL_S = 0.1

TIMED_DRIVE_MIN_S = 0.5
TIMED_DRIVE_MAX_S = 10.0
TIMED_DRIVE_DEFAULT_S = 2.0
TIMED_DRIVE_TICK_S = 0.05

EMERGENCY_LOCKOUT_S = 10.0             # after an emergency stop, all driving input is ignored this long

# ==========================================
# ULTRASONIC SENSOR (ARDUINO NANO OVER USB)
# ==========================================
# The front MaxSonar MB1240 is read by an Arduino Nano (sketch: arduino/ultrasonic_nano), which
# sends "DIST:<cm>" lines to the Pi over USB. See README "Ultrasonic sensor".
ULTRASONIC_ENABLED = True
# "auto": first of /dev/serial/by-id/*, /dev/ttyUSB*, /dev/ttyACM*. Set a fixed path (best:
# the /dev/serial/by-id/... name of the Nano) if other USB serial devices are plugged in.
DISTANCE_SERIAL_PORT = "auto"
DISTANCE_BAUD = 115200                 # must match BAUD in the Arduino sketch
# Regex applied to every text line from the Nano; group 1 must be the front distance.
FRONT_DISTANCE_REGEX = r"^DIST:(\d+(?:\.\d+)?)$"
FRONT_DISTANCE_TO_CM = 1.0             # factor from the firmware's unit to cm (mm -> 0.1)
# MB1240 range: 20..765 cm (closer objects read ~20 cm). Readings outside are dropped. The
# maximum must cover the full range, or open road would count as "no data" and stop the car.
DISTANCE_MIN_VALID_CM = 15.0
DISTANCE_MAX_VALID_CM = 800.0
DISTANCE_MEDIAN_WINDOW = 3             # median over the last N readings filters single outliers
DISTANCE_MAX_AGE_S = 0.5               # older readings count as "no data"

OBSTACLE_STOP_CM = 40.0                # block driving forward below this front distance
OBSTACLE_RELEASE_CM = 45.0             # ... until the distance is above this again (hysteresis)
# Self-driving: when the ultrasonic sensor stops the car, the camera decides what happens next.
# An object YOLO detects in front (box centre within this middle fraction of the frame width)
# -> wait and drive on once it is removed. Nothing recognised (e.g. a wall) -> end self-driving.
OBSTACLE_CAMERA_CENTER_BAND = 0.6
OBSTACLE_CAMERA_MIN_CONFIDENCE = 0.4
OBSTACLE_RESUME_AFTER_S = 1.0          # object must be gone this long before driving on

# ==========================================
# MODE BUTTONS (BCM pin numbers)
# ==========================================
# Wiring: each button between its GPIO pin and GND; the internal pull-up is used.
BUTTON_MANUAL_PIN = 23                 # -> normal mode (WASD steering)
BUTTON_SELF_DRIVING_PIN = 24           # -> self-driving mode
BUTTON_PULL_UP = True
BUTTON_BOUNCE_S = 0.05

# ==========================================
# SELF-DRIVING (AUTOPILOT)
# ==========================================
AUTOPILOT_LOOP_HZ = 10
AUTOPILOT_CRUISE_SPEED = 25            # percent; still limited by the max. speed setting
AUTOPILOT_MAX_PERCEPTION_AGE_S = 1.0   # stop if the camera/detection stalls longer than this

TRAFFIC_LIGHT_MIN_CONFIDENCE = 0.5
# A traffic light counts as "close" once its box is at least this fraction of the frame height.
# Calibrate on the real track: place the car where it should stop and read the ratio.
TRAFFIC_LIGHT_STOP_HEIGHT_RATIO = 0.20
TRAFFIC_LIGHT_RESUME_AFTER_S = 1.0     # keep stopping this long after the light was last seen close

# ==========================================
# CAMERA & OBJECT DETECTION
# ==========================================
CAMERA_INDEX = 0
# Capture backend: "v4l2" talks to the webcam directly on Linux. OpenCV's default on the Pi can
# be GStreamer, which handles resolution/FPS changes very slowly or not at all.
# If the backend cannot open the camera, OpenCV's default backend is used instead.
CAMERA_BACKEND = "v4l2"                # "v4l2" or "any"
CAMERA_RESOLUTION = (640, 480)         # weak WLAN / low video FPS: try (320, 240)
CAMERA_FPS = 30                        # lower = less CPU on the Pi and less WLAN traffic
CAMERA_WARMUP_S = 1.0

YOLO_MODEL = PROJECT_ROOT / "yolov8n.pt"
YOLO_INPUT_SIZE = 640                  # multiple of 32; smaller = faster, misses distant objects
CONFIDENCE_MIN = 0.35
NMS_THRESHOLD = 0.45

OPENCV_THREADS = 4                     # Pi 3 B+: 4 cores
JPEG_QUALITY = 70
STREAM_MAX_FPS = 30                    # browser video rate, independent of the detection rate

# ==========================================
# WLAN LINK BETWEEN PI AND PC
# ==========================================
COMMAND_MAX_AGE_S = 0.5                # Pi: reject commands based on older frames / status
LINK_TIMEOUT_S = 0.5                   # Pi: end a timed drive if the PC is silent this long
LINK_LOST_S = 3.0                      # Pi: switch self-driving off if the PC is silent this long
FRAME_WAIT_S = 1.0                     # Pi: max. wait for a new camera frame per request
FRAME_TIMEOUT_S = 2.0                  # PC: must be longer than FRAME_WAIT_S
COMMAND_TIMEOUT_S = 0.5                # PC: give up on a command / status request after this
STATUS_INTERVAL_S = 0.1                # PC: how often the car's status is fetched
STATUS_MAX_AGE_S = 1.0                 # PC: show "no connection" after this long without status

# ==========================================
# DIAGNOSTICS
# ==========================================
LOG_DIR = PROJECT_ROOT / "logs"
HEALTH_INTERVAL_S = 1.0                # how often the Pi's power/temperature flags are read
PWM_CHECK_INTERVAL_S = 0.5             # how often the PCA9685 is checked for a reset
CAMERA_REOPEN_AFTER_FAILS = 50         # consecutive failed reads (~1 s) before reopening the camera
PWM_REFRESH_INTERVAL_S = 0.5           # re-send all PWM outputs this often (heals lost I2C writes)
AUTOPILOT_COMMAND_TIMEOUT_S = 0.5      # self-driving: motor to neutral if the autopilot goes silent

# Freeze detection: max. seconds between heartbeats of each worker before it is reported as
# stalled (with the stacks of all threads) in the log.
STALL_LIMITS_S = {
    "camera": 3.0, "detection": 6.0, "mjpeg": 5.0, "autopilot": 2.0, "watchdog": 2.0, "pwm": 2.0,
}
LOCK_STALL_S = 2.0                     # controller lock held longer than this = stall
FREEZE_DUMP_AFTER_S = 5.0              # whole process frozen this long -> stacks to logs/crash.log
LOW_MEMORY_MB = 100                    # warn below this much available RAM (Pi 3B+: 1 GB total)
MEMORY_LOG_INTERVAL_S = 60.0

# ==========================================
# WEB SERVER
# ==========================================
WEB_HOST = "0.0.0.0"
WEB_PORT = 5000                        # Pi: commands and camera frames
PC_WEB_PORT = 8000                     # PC: cockpit (macOS itself uses port 5000 for AirPlay)
