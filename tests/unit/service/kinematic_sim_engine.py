import math
from collections.abc import Sequence

import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model import (
    EngineCapabilities,
    LaserSpec,
    ObstaclePose,
    Pose,
    RobotBodySpec,
    Twist,
    WorldModel,
)
from nuuops_sim.port import SimEnginePort


class KinematicSimEngine(SimEnginePort):
    """Moves the robot exactly as commanded, with no walls and no scans."""

    def __init__(self, start: Pose) -> None:
        self._pose = start
        self._velocity = Twist(0.0, 0.0)

    def capabilities(self) -> EngineCapabilities:
        raise NotImplementedError

    def reset(self, world: WorldModel, body: RobotBodySpec, start: Pose) -> None:
        raise NotImplementedError

    def set_body_velocity(self, twist: Twist) -> None:
        self._velocity = twist

    def set_obstacle_poses(self, obstacles: Sequence[ObstaclePose]) -> None:
        raise NotImplementedError

    def step(self, dt_s: float) -> None:
        heading_rad = math.radians(self._pose.heading_deg)
        travel_mm = self._velocity.linear_mm_s * dt_s
        self._pose = Pose(
            self._pose.x_mm + travel_mm * math.cos(heading_rad),
            self._pose.y_mm + travel_mm * math.sin(heading_rad),
            self._pose.heading_deg + self._velocity.angular_deg_s * dt_s,
        )

    def true_pose(self) -> Pose:
        return self._pose

    def true_velocity(self) -> Twist:
        return self._velocity

    def cast_rays(self, laser: LaserSpec) -> NDArray[np.float64]:
        raise NotImplementedError
