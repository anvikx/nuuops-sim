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


class FakeSimEnginePort(SimEnginePort):
    """Ideal engine: reaches the commanded velocity at once and records each command."""

    def __init__(self) -> None:
        self.velocities: list[Twist] = []
        self._velocity = Twist(0.0, 0.0)

    def capabilities(self) -> EngineCapabilities:
        raise NotImplementedError

    def reset(self, world: WorldModel, body: RobotBodySpec, start: Pose) -> None:
        raise NotImplementedError

    def set_body_velocity(self, twist: Twist) -> None:
        self.velocities.append(twist)
        self._velocity = twist

    def set_obstacle_poses(self, obstacles: Sequence[ObstaclePose]) -> None:
        raise NotImplementedError

    def step(self, dt_s: float) -> None:
        del dt_s  # the ideal engine has no dynamics

    def true_pose(self) -> Pose:
        raise NotImplementedError

    def true_velocity(self) -> Twist:
        return self._velocity

    def cast_rays(self, laser: LaserSpec) -> NDArray[np.float64]:
        raise NotImplementedError
