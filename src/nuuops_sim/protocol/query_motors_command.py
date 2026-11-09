"""Bare queryMotors (ArclBridge.java:401)."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class QueryMotorsCommand:
    command_text: str
