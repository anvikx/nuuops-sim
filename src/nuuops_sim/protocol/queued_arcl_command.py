from dataclasses import dataclass

from nuuops_sim.protocol.arcl_command import ArclCommand


@dataclass(frozen=True, slots=True)
class QueuedArclCommand:
    """A parsed command with the session that must get the reply."""

    session_id: str
    command: ArclCommand
