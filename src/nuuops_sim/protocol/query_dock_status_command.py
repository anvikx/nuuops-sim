"""Bare queryDockStatus (ARCL manual 5.74, vault arcl_commands.md:712-719).

NuuOps does not send it.
"""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class QueryDockStatusCommand:
    command_text: str
