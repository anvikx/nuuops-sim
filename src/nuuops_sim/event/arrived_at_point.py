from dataclasses import dataclass

from nuuops_sim.model.pose import Pose


@dataclass(frozen=True, slots=True)
class ArrivedAtPoint:
    """Robot reached a free point."""

    stamp_us: int
    target: Pose
