"""Bare dock. NuuOps sends it with no arguments (ArclCommand.java:36)."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class DockCommand:
    command_text: str
