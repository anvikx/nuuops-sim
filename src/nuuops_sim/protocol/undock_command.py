"""Bare undock (vault arcl_commands.md:190-210). NuuOps does not send it yet."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class UndockCommand:
    command_text: str
