"""PCA9685 PWM driver for RC servos and ESCs."""
import board
import busio
from adafruit_pca9685 import PCA9685

from .. import config


class PwmDriver:
    """Sends RC pulses (in microseconds) to the channels of a PCA9685 over I2C."""

    def __init__(self, frequency_hz=config.PWM_FREQUENCY_HZ):
        self._period_us = 1_000_000 / frequency_hz
        i2c = busio.I2C(board.SCL, board.SDA)
        self._pca = PCA9685(i2c)
        self._pca.frequency = frequency_hz

    def set_pulse_us(self, channel, microseconds):
        """Send an RC pulse in µs; a value <= 0 switches the channel off."""
        if microseconds <= 0:
            self._pca.channels[channel].duty_cycle = 0
        else:
            self._pca.channels[channel].duty_cycle = int(microseconds / self._period_us * 65535)

    def close(self):
        self._pca.deinit()
