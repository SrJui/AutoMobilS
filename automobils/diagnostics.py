"""Logging setup and system health monitoring (power supply, temperature).

Everything is logged with timestamps to the console and to ``logs/automobils.log``, so after
a failure the log shows what happened right before it, even after a reboot.
"""
import faulthandler
import logging
import logging.handlers
import shutil
import subprocess
import threading
import time

from . import config

log = logging.getLogger("automobils.health")

# Bits of `vcgencmd get_throttled`
_THROTTLE_FLAGS = {
    0: "under-voltage NOW",
    1: "ARM frequency capped NOW",
    2: "throttled NOW",
    3: "soft temperature limit NOW",
    16: "under-voltage occurred",
    17: "frequency capping occurred",
    18: "throttling occurred",
    19: "soft temperature limit occurred",
}


def setup_logging(log_dir=config.LOG_DIR):
    log_dir.mkdir(parents=True, exist_ok=True)
    fmt = logging.Formatter("%(asctime)s %(levelname)-7s [%(name)s] %(message)s")
    root = logging.getLogger()
    root.setLevel(logging.INFO)

    console = logging.StreamHandler()
    console.setFormatter(fmt)
    root.addHandler(console)

    file_handler = logging.handlers.RotatingFileHandler(
        log_dir / "automobils.log", maxBytes=2_000_000, backupCount=3, encoding="utf-8")
    file_handler.setFormatter(fmt)
    root.addHandler(file_handler)
    logging.getLogger("werkzeug").setLevel(logging.WARNING)  # no line per status poll

    # A crashing background thread must never die silently again.
    def thread_excepthook(args):
        logging.getLogger("automobils.thread").critical(
            "Thread '%s' crashed", args.thread.name if args.thread else "?",
            exc_info=(args.exc_type, args.exc_value, args.exc_traceback))
    threading.excepthook = thread_excepthook

    # Hard crashes inside C libraries (OpenCV, ...) dump a Python traceback here.
    faulthandler.enable(open(log_dir / "crash.log", "a", encoding="utf-8"))
    logging.getLogger("automobils").info("===== start =====")


class SystemHealth:
    """Polls the Pi's under-voltage/throttling flags and CPU temperature.

    Changes are logged; ``snapshot()`` gives the latest values for the cockpit. On machines
    without ``vcgencmd`` (not a Pi) it does nothing.
    """

    def __init__(self, interval_s=config.HEALTH_INTERVAL_S):
        self.interval_s = interval_s
        self.available = shutil.which("vcgencmd") is not None
        self.throttled = 0
        self.flags = []
        self.cpu_temp_c = None

    def start(self):
        if not self.available:
            log.info("vcgencmd not found: power/temperature monitoring disabled")
            return
        threading.Thread(target=self._loop, daemon=True, name="health").start()

    def _loop(self):
        while True:
            try:
                self._poll()
            except Exception as exc:
                log.warning("Health poll failed: %r", exc)
            time.sleep(self.interval_s)

    def _poll(self):
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True,
                             timeout=2).stdout  # e.g. "throttled=0x50005"
        value = int(out.strip().split("=")[1], 16)
        if value != self.throttled:
            flags = [name for bit, name in _THROTTLE_FLAGS.items() if value & (1 << bit)]
            level = logging.ERROR if value & 0x1 else logging.WARNING if value else logging.INFO
            log.log(level, "Power/throttle state 0x%x: %s", value, ", ".join(flags) or "OK")
            self.throttled, self.flags = value, flags
        try:
            with open("/sys/class/thermal/thermal_zone0/temp") as f:
                self.cpu_temp_c = int(f.read()) / 1000
        except OSError:
            pass

    @property
    def under_voltage_now(self):
        return bool(self.throttled & 0x1)

    @property
    def under_voltage_occurred(self):
        return bool(self.throttled & (1 << 16))

    def snapshot(self):
        return {
            "available": self.available,
            "under_voltage_now": self.under_voltage_now,
            "under_voltage_occurred": self.under_voltage_occurred,
            "flags": self.flags,
            "cpu_temp_c": self.cpu_temp_c,
        }
