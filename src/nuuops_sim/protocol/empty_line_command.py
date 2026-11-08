"""Blank line. The robot ignores it, so the session sends no reply."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class EmptyLineCommand:
    command_text: str
