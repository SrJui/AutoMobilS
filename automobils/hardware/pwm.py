"""PCA9685 PWM driver for RC servos and ESCs, with I2C error recovery."""
import logging

import board
import busio
from adafruit_pca9685 import PCA9685

from .. import config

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
