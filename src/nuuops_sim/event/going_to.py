from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class GoingTo:
    """Robot started driving to a named goal."""

    stamp_us: int
    goal_name: str
