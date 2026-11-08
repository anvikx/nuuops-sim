from abc import ABC, abstractmethod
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


class SimEnginePort(ABC):
    """Physics and ray casting behind one seam, so an engine can be swapped.

    Call order each tick: set_obstacle_poses, set_body_velocity, step, then read.
    Every method except capabilities and reset raises RuntimeError before the first reset.
    """

    @abstractmethod
    def capabilities(self) -> EngineCapabilities: ...

    @abstractmethod
    def reset(self, world: WorldModel, body: RobotBodySpec, start: Pose) -> None: ...

    @abstractmethod
    def set_body_velocity(self, twist: Twist) -> None: ...

    @abstractmethod
    def set_obstacle_poses(self, obstacles: Sequence[ObstaclePose]) -> None: ...

    @abstractmethod
    def step(self, dt_s: float) -> None:
        """Raises ValueError when dt_s is not the engine step time. Fail closed: a silent
        other step would break the fixed tick of virtual time."""

    @abstractmethod
    def true_pose(self) -> Pose: ...

    @abstractmethod
    def true_velocity(self) -> Twist: ...

    @abstractmethod
    def cast_rays(self, laser: LaserSpec) -> NDArray[np.float64]:
        """True ranges in mm, one per beam, as of the last step."""
