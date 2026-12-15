"""Self-driving mode: a rule-based autopilot.

Each rule looks at the latest VisionResult and may propose a (partial) DriveCommand. Rules are
evaluated in priority order and merged field by field, so e.g. a stop rule can set the
throttle while a lane-following rule still controls the steering.
"""
from .autopilot import Autopilot, merge_commands
from .command import DriveCommand
from .rules import Rule, default_rules
from .world import WorldState

__all__ = ["Autopilot", "DriveCommand", "Rule", "WorldState", "default_rules", "merge_commands"]
