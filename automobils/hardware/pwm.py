"""PCA9685 PWM driver for RC servos and ESCs, with I2C error recovery."""
import logging
import threading
import time

import board
import busio
from adafruit_pca9685 import PCA9685

from .. import config
from ..diagnostics import beat

log = logging.getLogger("automobils.pwm")

_MODE1_SLEEP = 0x10


class PwmDriver:
    """Sends RC pulses (in microseconds) to the channels of a PCA9685 over I2C.

    Motor noise or voltage dips can make I2C transfers fail, or reset the PCA9685 (after a
    reset it sleeps and outputs nothing). Errors are logged and counted instead of crashing
    the caller, and ``check()`` detects a reset chip and restores frequency and all pulses.
    """

    def __init__(self, frequency_hz=config.PWM_FREQUENCY_HZ):
        self._frequency_hz = frequency_hz
        self._period_us = 1_000_000 / frequency_hz
        i2c = busio.I2C(board.SCL, board.SDA)
        self._pca = PCA9685(i2c)
        self._pca.frequency = frequency_hz
        self._expected_prescale = self._pca.prescale_reg
        self._pulses = {}          # last commanded pulse per channel, to restore after a reset
        self.error_count = 0       # failed I2C transfers
        self.reset_count = 0       # detected PCA9685 resets

    def set_pulse_us(self, channel, microseconds):
        """Send an RC pulse in µs; a value <= 0 switches the channel off."""
        self._pulses[channel] = microseconds
        try:
            self._write(channel, microseconds)
        except OSError as exc:
            self.error_count += 1
            log.warning("I2C write to channel %d failed (%r), re-initialising PCA9685", channel, exc)
            self._recover()

    def _write(self, channel, microseconds):
        if microseconds <= 0:
            self._pca.channels[channel].duty_cycle = 0
        else:
            self._pca.channels[channel].duty_cycle = int(microseconds / self._period_us * 65535)

    def check(self):
        """Verify the PCA9685 is still configured; restore it if it was reset.

        Returns True if the chip is (again) working.
        """
        try:
            mode1 = self._pca.mode1_reg
            prescale = self._pca.prescale_reg
        except OSError as exc:
            self.error_count += 1
            log.warning("I2C read from PCA9685 failed (%r)", exc)
            return self._recover()
        if mode1 & _MODE1_SLEEP or prescale != self._expected_prescale:
            self.reset_count += 1
            log.error("PCA9685 was reset (MODE1=0x%02x, PRESCALE=%d, expected %d) - "
                      "likely a voltage dip or motor noise; restoring", mode1, prescale,
                      self._expected_prescale)
            return self._recover()
        return True

    def _recover(self):
        try:
            self._pca.reset()
            self._pca.frequency = self._frequency_hz
            for channel, pulse in self._pulses.items():
                self._write(channel, pulse)
        except OSError as exc:
            self.error_count += 1
            log.error("PCA9685 recovery failed (%r)", exc)
            return False
        log.info("PCA9685 restored")
        return True

    def close(self):
        self._pca.deinit()


class PwmOutputThread:
    """Non-blocking front end for PwmDriver: all I2C traffic happens in one background thread.

    ``set_pulse_us`` only records the wanted pulse and returns immediately, so a slow or
    hanging I2C transfer can never block the controller (mode switches, stops, the cockpit).
    The thread writes changes right away, re-sends all outputs every
    ``refresh_interval_s`` (heals lost writes) and checks the PCA9685 for resets.
    """

    def __init__(self, driver, refresh_interval_s=config.PWM_REFRESH_INTERVAL_S):
        self.driver = driver
        self.refresh_interval_s = refresh_interval_s
        self.ok = True
        self._desired = {}
        self._dirty = set()
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._running = False
        self._thread = None

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True, name="pwm")
        self._thread.start()

    def set_pulse_us(self, channel, microseconds):
        with self._lock:
            self._desired[channel] = microseconds
            self._dirty.add(channel)
        self._wake.set()

    def check(self):
        """Non-blocking: result of the output thread's last PCA9685 check."""
        return self.ok

    @property
    def error_count(self):
        return self.driver.error_count

    @property
    def reset_count(self):
        return self.driver.reset_count

    def _next_dirty(self):
        """Pop one changed channel with its *current* wanted pulse (never a stale snapshot)."""
        with self._lock:
            if not self._dirty:
                return None
            channel = self._dirty.pop()
            return channel, self._desired[channel]

    def _drain(self):
        started = time.monotonic()
        while True:
            item = self._next_dirty()
            if item is None:
                break
            self.driver.set_pulse_us(*item)
            beat("pwm")
        took = time.monotonic() - started
        if took > 0.2:
            log.warning("PWM writes took %.2f s (I2C slow or hanging?)", took)

    def _loop(self):
        next_refresh = 0.0
        while self._running:
            beat("pwm")
            self._wake.wait(timeout=0.1)
            self._wake.clear()
            now = time.monotonic()
            if now >= next_refresh:
                next_refresh = now + self.refresh_interval_s
                self.ok = self.driver.check()
                with self._lock:
                    self._dirty.update(self._desired)  # re-send everything
            self._drain()

    def close(self):
        """Stop the thread, write the final outputs directly, release the chip."""
        self._running = False
        self._wake.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        with self._lock:
            self._dirty.update(self._desired)
        self._drain()
        self.driver.close()
