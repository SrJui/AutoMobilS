"""Serial link to the Arduino Nano (USB), which reads the front ultrasonic sensor."""
import glob
import logging
import re
import statistics
import threading
import time
from collections import deque

from .. import config

log = logging.getLogger("automobils.distance")

# Searched in this order when DISTANCE_SERIAL_PORT = "auto". by-id names stay the same when the
# Nano re-enumerates (e.g. after a voltage dip), ttyUSB0 may then become ttyUSB1.
AUTO_PORT_PATTERNS = (
    "/dev/serial/by-id/*",
    "/dev/ttyUSB*",   # Nano with CH340 or FTDI USB chip
    "/dev/ttyACM*",   # Nano Every / boards with native USB
)


def find_serial_port(port=config.DISTANCE_SERIAL_PORT):
    """Resolve "auto" to the first serial device found, or return ``port`` unchanged."""
    if port != "auto":
        return port
    for pattern in AUTO_PORT_PATTERNS:
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]
    return None


class DistanceParser:
    """Turns text lines from the sensor board into front distances in cm.

    The line format comes from config (FRONT_DISTANCE_REGEX, FRONT_DISTANCE_TO_CM). Invalid
    readings are dropped and a median over the last few readings filters single outliers.
    """

    def __init__(self, pattern=config.FRONT_DISTANCE_REGEX, to_cm=config.FRONT_DISTANCE_TO_CM,
                 min_cm=config.DISTANCE_MIN_VALID_CM, max_cm=config.DISTANCE_MAX_VALID_CM,
                 median_window=config.DISTANCE_MEDIAN_WINDOW):
        self.pattern = re.compile(pattern)
        self.to_cm = to_cm
        self.min_cm = min_cm
        self.max_cm = max_cm
        self._recent = deque(maxlen=max(1, median_window))

    def feed(self, line):
        """Return the filtered distance in cm, or None if the line holds no valid reading."""
        match = self.pattern.search(line)
        if not match:
            return None
        try:
            distance = float(match.group(1)) * self.to_cm
        except (ValueError, IndexError):
            return None
        if not self.min_cm <= distance <= self.max_cm:
            return None
        self._recent.append(distance)
        return statistics.median(self._recent)


class SerialDistanceLink:
    """Reads lines from the sensor board's serial port in a background thread.

    ``on_front_distance(cm)`` is called for every valid (filtered) front distance reading.
    The serial port is searched and reopened automatically if it fails or disappears.
    """

    def __init__(self, on_front_distance, port=config.DISTANCE_SERIAL_PORT,
                 baud=config.DISTANCE_BAUD, parser=None):
        self.on_front_distance = on_front_distance
        self.port = port
        self.baud = baud
        self.parser = parser or DistanceParser()
        self.last_line = ""
        self._running = False
        self._serial = None

    def start(self):
        self._running = True
        threading.Thread(target=self._loop, daemon=True, name="distance").start()

    def _loop(self):
        import serial  # pyserial; only needed when the sensor is enabled

        while self._running:
            port = find_serial_port(self.port)
            try:
                if port is None:
                    raise OSError("no serial device found (is the Nano plugged in?)")
                with serial.Serial(port, self.baud, timeout=0.5) as ser:
                    self._serial = ser
                    # Opening the port resets a classic Nano; its first reading follows ~2 s later.
                    log.info("Listening on %s @ %d baud", port, self.baud)
                    while self._running:
                        raw = ser.readline()
                        if not raw:
                            continue
                        line = raw.decode("ascii", errors="replace").strip()
                        self.last_line = line
                        distance = self.parser.feed(line)
                        if distance is not None:
                            self.on_front_distance(distance)
            except Exception as exc:
                log.warning("Serial error on %s: %r, retrying in 2 s", port, exc)
                time.sleep(2.0)
            finally:
                self._serial = None

    def close(self):
        self._running = False
        ser = self._serial
        if ser is not None:
            ser.close()
