from dataclasses import dataclass

from nuuops_sim.model.pose import Pose


@dataclass(frozen=True, slots=True)
class Goal:
    name: str
    pose: Pose
