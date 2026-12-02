from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class DeltaHeadingTask:
    """Turn on the spot by an angle, positive is counterclockwise. 450 turns 450 degrees."""

    label: str
    delta_deg: int
