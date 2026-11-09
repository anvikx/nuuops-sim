from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class OutboundLine:
    """One line waiting for its virtual send time."""

    due_us: int
    session_id: str
    text: str
