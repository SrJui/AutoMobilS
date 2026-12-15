"""Base behaviour: drive straight ahead slowly."""
from ..command import DriveCommand
from .base import Rule


class CruiseRule(Rule):
    name = "cruise"

    def __init__(self, speed):
        self.speed = speed

    def evaluate(self, vision, now):
        return DriveCommand(throttle=self.speed, steering=0, reason="Cruising")
