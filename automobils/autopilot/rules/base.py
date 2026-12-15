"""Base class for autopilot rules."""
from abc import ABC, abstractmethod


class Rule(ABC):
    """One driving behaviour, e.g. "stop at traffic lights" or "follow the lane".

    Rules are evaluated in priority order on every autopilot tick. To add a new behaviour,
    subclass Rule, implement ``evaluate`` and add an instance to ``default_rules()``.
    """

    name = "rule"

    @abstractmethod
    def evaluate(self, vision, now):
        """Return a DriveCommand (fields may be None) or None if the rule has no opinion.

        ``vision`` is the latest VisionResult, ``now`` is time.time().
        """

    def reset(self):
        """Forget internal state; called whenever self-driving mode is entered."""
