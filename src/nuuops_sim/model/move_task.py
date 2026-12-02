from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class MoveTask:
    """Drive straight, back for a negative distance. It never goes around an obstacle."""

    label: str
    distance_mm: int
