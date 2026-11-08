"""Bare stop. NuuOps sends it with no arguments (ArclCommand.java:31)."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class StopCommand:
    command_text: str
