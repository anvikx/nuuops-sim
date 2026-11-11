"""Bare undock (vault arcl_commands.md:183-201). NuuOps does not send it yet."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class UndockCommand:
    command_text: str
