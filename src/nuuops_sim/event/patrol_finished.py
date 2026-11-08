from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class PatrolFinished:
    """Robot finished a patrol route."""

    stamp_us: int
    route_name: str
