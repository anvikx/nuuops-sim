from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class Arrived:
    """Robot reached a named goal."""

    stamp_us: int
    goal_name: str
