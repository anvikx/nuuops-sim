from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class CommandEvent:
    """An ARCL command arrived on a session, for the run log."""

    stamp_us: int
    session_id: str
    command_text: str
