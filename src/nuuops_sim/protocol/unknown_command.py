"""Any word the parser does not type. The session answers it as an unknown command."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class UnknownCommand:
    command_text: str
