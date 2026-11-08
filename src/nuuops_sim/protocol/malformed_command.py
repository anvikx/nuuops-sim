"""A known word with bad arguments. The session answers it with the reason."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class MalformedCommand:
    command_text: str
    reason: str
