from dataclasses import dataclass

from nuuops_sim.model.pose import Pose


@dataclass(frozen=True, slots=True)
class FailedGoingToPoint:
    """Robot could not reach a free point. A point has no name, so the pose identifies it."""

    stamp_us: int
    target: Pose
    failure_reason: str
