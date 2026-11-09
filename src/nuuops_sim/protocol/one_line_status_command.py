"""Bare oneLineStatus (ArclBridge.java:361)."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class OneLineStatusCommand:
    command_text: str
