from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class Stopping:
    """Robot began to decelerate after a stop command."""

    stamp_us: int
