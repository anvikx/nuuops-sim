"""Bare faultsGet (ArclBridge.java:408)."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class GetFaultsCommand:
    command_text: str
