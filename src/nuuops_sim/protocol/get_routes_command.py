"""Bare getRoutes (ArclCommand.java:56)."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class GetRoutesCommand:
    command_text: str
