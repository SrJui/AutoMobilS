"""Physical push buttons for switching the drive mode."""
import logging

from gpiozero import Button

from .. import config

log = logging.getLogger("automobils.buttons")


class ModeButtons:
    """Calls ``on_manual`` / ``on_self_driving`` when the corresponding GPIO button is pressed.

    Callbacks run in gpiozero's background thread. Every press is logged.
    """

    def __init__(self, on_manual, on_self_driving,
                 manual_pin=config.BUTTON_MANUAL_PIN,
                 self_driving_pin=config.BUTTON_SELF_DRIVING_PIN,
                 pull_up=config.BUTTON_PULL_UP, bounce_s=config.BUTTON_BOUNCE_S):
        self._manual = Button(manual_pin, pull_up=pull_up, bounce_time=bounce_s)
        self._self_driving = Button(self_driving_pin, pull_up=pull_up, bounce_time=bounce_s)
        self._manual.when_pressed = lambda: self._pressed(manual_pin, on_manual)
        self._self_driving.when_pressed = lambda: self._pressed(self_driving_pin, on_self_driving)

    @staticmethod
    def _pressed(pin, callback):
        log.info("Button GPIO %d pressed", pin)
        try:
            callback()
        except Exception:
            log.exception("Button GPIO %d handler failed", pin)

    def close(self):
        self._manual.close()
        self._self_driving.close()
