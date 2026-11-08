from dataclasses import dataclass

from nuuops_sim.model.pose import Pose


@dataclass(frozen=True, slots=True)
class GoingToPoint:
    """Robot started driving to a free point."""

    stamp_us: int
    target: Pose
