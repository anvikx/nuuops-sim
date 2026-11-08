from dataclasses import dataclass

from nuuops_sim.model.pose import Pose
from nuuops_sim.model.twist import Twist


@dataclass(frozen=True, slots=True)
class Odometry:
    pose: Pose
    twist: Twist
    distance_mm: float
