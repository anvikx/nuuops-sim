from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class FailedGoingTo:
    """Robot could not reach a named goal."""

    stamp_us: int
    goal_name: str
    failure_reason: str
