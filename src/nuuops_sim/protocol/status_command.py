"""Bare status (ArclCommand.java:54)."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class StatusCommand:
    command_text: str
