"""ARCL doTask tasks the sim runs. The label is the task text as sent, for the reply lines."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class MoveTask:
    """Drive straight, back for a negative distance. It never goes around an obstacle."""

    label: str
    distance_mm: int


@dataclass(frozen=True, slots=True)
class SetHeadingTask:
    """Turn on the spot to a map heading."""

    label: str
    heading_deg: int


@dataclass(frozen=True, slots=True)
class DeltaHeadingTask:
    """Turn on the spot by an angle, positive is counterclockwise. 450 turns 450 degrees."""

    label: str
    delta_deg: int


type RobotTask = MoveTask | SetHeadingTask | DeltaHeadingTask
