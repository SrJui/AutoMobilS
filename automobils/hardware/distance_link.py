"""Serial link to the STM32, which reads the ultrasonic sensor(s)."""
import logging
import re
import statistics
import threading
import time
from collections import deque

from .. import config

log = logging.getLogger("automobils.stm32")


class DistanceParser:
    """Turns text lines from the STM32 into front distances in cm.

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


class Stm32Link:
    """Reads lines from the STM32 UART in a background thread.

    ``on_front_distance(cm)`` is called for every valid (filtered) front distance reading.
    The serial port is reopened automatically if it fails.
    """

    def __init__(self, on_front_distance, port=config.STM32_SERIAL_PORT, baud=config.STM32_BAUD,
                 parser=None):
        self.on_front_distance = on_front_distance
        self.port = port
        self.baud = baud
        self.parser = parser or DistanceParser()
        self.last_line = ""
        self._running = False
        self._serial = None

    def start(self):
        self._running = True
        threading.Thread(target=self._loop, daemon=True, name="stm32").start()

    def _loop(self):
        import serial  # pyserial; only needed when the sensor is enabled

        while self._running:
            try:
                with serial.Serial(self.port, self.baud, timeout=0.5) as ser:
                    self._serial = ser
                    log.info("Listening on %s @ %d baud", self.port, self.baud)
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
                log.warning("Serial error: %r, retrying in 2 s", exc)
                time.sleep(2.0)
            finally:
                self._serial = None

    def close(self):
        self._running = False
        ser = self._serial
        if ser is not None:
            ser.close()
