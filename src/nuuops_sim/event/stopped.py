from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class Stopped:
    """Robot is at rest after a stop command."""

    stamp_us: int
