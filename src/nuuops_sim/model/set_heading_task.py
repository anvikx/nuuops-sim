from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class SetHeadingTask:
    """Turn on the spot to a map heading."""

    label: str
    heading_deg: int
