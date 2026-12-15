"""Logging, system health (power, temperature, memory) and freeze detection.

Everything is logged with timestamps to the console and to ``logs/automobils.log``, so after
a failure the log shows what happened right before it, even after a reboot.
"""
import faulthandler
import logging
import logging.handlers
import shutil
import subprocess
import sys
import threading
import time
import traceback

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

_crash_file = None


def setup_logging(log_dir=config.LOG_DIR):
    global _crash_file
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

    # Hard crashes and complete freezes (see StallMonitor) dump all Python stacks here.
    _crash_file = open(log_dir / "crash.log", "a", encoding="utf-8")
    faulthandler.enable(_crash_file)
    logging.getLogger("automobils").info("===== start =====")


# ----------------------------------------------------------------------
# Freeze detection
# ----------------------------------------------------------------------
_beats = {}


def beat(name):
    """Called regularly by every worker loop to show it is still alive."""
    _beats[name] = time.monotonic()


def thread_stacks():
    """Python stack of every running thread, as text."""
    names = {t.ident: t.name for t in threading.enumerate()}
    parts = []
    for ident, frame in sys._current_frames().items():
        parts.append(f"--- thread {names.get(ident, ident)} ---\n" + "".join(traceback.format_stack(frame)))
    return "\n".join(parts)


class StallMonitor:
    """Logs which worker stopped making progress, with the stacks of all threads.

    ``limits`` maps heartbeat names (see ``beat``) to the maximum seconds between beats.
    ``locks`` maps names to locks that must be acquirable within the stall limit.
    If even this monitor cannot run (the whole Python process is frozen), faulthandler's
    C-level timer writes all stacks to logs/crash.log.
    """

    def __init__(self, limits=None, locks=None, interval_s=1.0):
        self.limits = dict(limits or config.STALL_LIMITS_S)
        self.locks = dict(locks or {})
        self.interval_s = interval_s
        self._stalled = set()

    def start(self):
        threading.Thread(target=self._loop, daemon=True, name="stall-monitor").start()

    def _loop(self):
        while True:
            if _crash_file is not None:  # re-arm: fires only if this loop stops running
                faulthandler.dump_traceback_later(config.FREEZE_DUMP_AFTER_S, exit=False,
                                                  file=_crash_file)
            try:
                self._check()
            except Exception:
                log.exception("Stall monitor error")
            time.sleep(self.interval_s)

    def _check(self):
        now = time.monotonic()
        stalled = {name for name, limit in self.limits.items()
                   if name in _beats and now - _beats[name] > limit}
        for name, lock in self.locks.items():
            if lock.acquire(timeout=config.LOCK_STALL_S):
                lock.release()
            else:
                stalled.add(f"lock:{name}")

        for name in sorted(stalled - self._stalled):
            age = now - _beats[name] if name in _beats else config.LOCK_STALL_S
            log.error("STALL: '%s' made no progress for %.1f s. Thread stacks:\n%s",
                      name, age, thread_stacks())
        for name in sorted(self._stalled - stalled):
            log.warning("'%s' is running again", name)
        self._stalled = stalled

    @property
    def stalled(self):
        return sorted(self._stalled)


# ----------------------------------------------------------------------
# System health
# ----------------------------------------------------------------------
def _meminfo():
    """(MemAvailable MB, SwapUsed MB, process RSS MB) on Linux, else Nones."""
    try:
        info = {}
        with open("/proc/meminfo") as f:
            for line in f:
                key, value = line.split(":", 1)
                info[key] = int(value.split()[0]) / 1024
        with open("/proc/self/status") as f:
            rss = next(int(l.split()[1]) / 1024 for l in f if l.startswith("VmRSS:"))
        return info["MemAvailable"], info["SwapTotal"] - info["SwapFree"], rss
    except (OSError, KeyError, StopIteration, ValueError):
        return None, None, None


class SystemHealth:
    """Polls the Pi's under-voltage/throttling flags, CPU temperature and memory.

    Changes are logged; ``snapshot()`` gives the latest values for the cockpit. Parts that
    are not available (not a Pi) are skipped.
    """

    def __init__(self, interval_s=config.HEALTH_INTERVAL_S):
        self.interval_s = interval_s
        self.available = shutil.which("vcgencmd") is not None
        self.throttled = 0
        self.flags = []
        self.cpu_temp_c = None
        self.mem_available_mb = self.swap_used_mb = self.rss_mb = None
        self._next_mem_log = 0.0

    def start(self):
        if not self.available:
            log.info("vcgencmd not found: power/temperature monitoring disabled")
        threading.Thread(target=self._loop, daemon=True, name="health").start()

    def _loop(self):
        while True:
            try:
                self._poll()
            except Exception as exc:
                log.warning("Health poll failed: %r", exc)
            time.sleep(self.interval_s)

    def _poll(self):
        if self.available:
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

        self.mem_available_mb, self.swap_used_mb, self.rss_mb = _meminfo()
        if self.mem_available_mb is not None:
            now = time.monotonic()
            low = self.mem_available_mb < config.LOW_MEMORY_MB
            if low or now >= self._next_mem_log:
                self._next_mem_log = now + config.MEMORY_LOG_INTERVAL_S
                log.log(logging.WARNING if low else logging.INFO,
                        "Memory: %.0f MB available, process %.0f MB, swap used %.0f MB, CPU %s °C",
                        self.mem_available_mb, self.rss_mb, self.swap_used_mb,
                        f"{self.cpu_temp_c:.0f}" if self.cpu_temp_c is not None else "?")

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
            "mem_available_mb": self.mem_available_mb,
            "low_memory": (self.mem_available_mb is not None
                           and self.mem_available_mb < config.LOW_MEMORY_MB),
        }
