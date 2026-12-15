"""The autopilot loop: vision -> rules -> drive command."""
import logging
import threading
import time

from .. import config
from ..control.modes import DriveMode
from ..diagnostics import beat
from .command import DriveCommand

log = logging.getLogger("automobils.autopilot")


def merge_commands(commands):
    """Merge partial commands in priority order: the first rule to set a field wins.

    Fields nobody set default to 0 (stand still, wheels straight). The reason is the one of the
    rule that decided the throttle, plus the steering rule's reason if another rule steers.
    A disengaging command ends self-driving and wins outright.
    """
    for cmd in commands:
        if cmd.disengage:
            return cmd
    throttle = steering = None
    throttle_reason = steering_reason = ""
    for cmd in commands:
        if throttle is None and cmd.throttle is not None:
            throttle, throttle_reason = cmd.throttle, cmd.reason
        if steering is None and cmd.steering is not None:
            steering, steering_reason = cmd.steering, cmd.reason
        if throttle is not None and steering is not None:
            break
    reason = throttle_reason
    if steering and steering_reason and steering_reason != throttle_reason:
        reason = f"{reason} | {steering_reason}" if reason else steering_reason
    return DriveCommand(throttle=throttle or 0, steering=steering or 0, reason=reason)


class Autopilot:
    """Runs the rule set at a fixed rate while the car is in self-driving mode.

    ``get_world`` returns the current WorldState. If its VisionResult is missing or older than
    ``max_vision_age_s`` the car stops: no fresh camera data, no driving.
    """

    def __init__(self, controller, get_world, rules,
                 loop_hz=config.AUTOPILOT_LOOP_HZ,
                 max_vision_age_s=config.AUTOPILOT_MAX_PERCEPTION_AGE_S):
        self.controller = controller
        self.get_world = get_world
        self.rules = list(rules)
        self.period_s = 1.0 / loop_hz
        self.max_vision_age_s = max_vision_age_s
        self.last_command = None
        self._was_active = False

    def start(self):
        threading.Thread(target=self._loop, daemon=True, name="autopilot").start()

    def decide(self, world, now):
        """Evaluate all rules and return the merged DriveCommand."""
        vision = world.vision
        if vision is None or now - vision.timestamp > self.max_vision_age_s:
            return DriveCommand(throttle=0, steering=0, reason="No fresh camera data -> stop")

        commands = []
        for rule in self.rules:
            cmd = rule.evaluate(world, now)
            if cmd is not None:
                commands.append(cmd)
                if cmd.is_complete:
                    break  # lower-priority rules cannot change anything any more
        return merge_commands(commands)

    def _loop(self):
        while True:
            time.sleep(self.period_s)
            beat("autopilot")
            active = self.controller.mode == DriveMode.SELF_DRIVING
            if active and not self._was_active:
                for rule in self.rules:
                    rule.reset()
            self._was_active = active
            if not active:
                continue

            try:
                cmd = self.decide(self.get_world(), time.time())
            except Exception as exc:  # a buggy rule must never leave the car driving
                cmd = DriveCommand(throttle=0, steering=0, reason=f"Autopilot error: {exc!r}")
            self.last_command = cmd
            try:
                if cmd.disengage:
                    self.controller.end_self_driving(cmd.reason)
                else:
                    self.controller.autopilot_drive(cmd.throttle, cmd.steering, cmd.reason)
            except Exception:
                log.exception("Autopilot could not send the drive command (continuing)")
