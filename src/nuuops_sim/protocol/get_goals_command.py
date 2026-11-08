"""Bare getGoals (ArclCommand.java:55)."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class GetGoalsCommand:
    command_text: str
