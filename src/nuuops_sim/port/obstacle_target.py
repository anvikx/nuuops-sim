from abc import ABC, abstractmethod

from nuuops_sim.model import ObstaclePlan


class ObstacleTarget(ABC):
    """Puts obstacles into the running world and takes them out again."""

    @abstractmethod
    def add(self, plan: ObstaclePlan) -> None:
        """Raises DuplicateObstacleError when the id is in use by any obstacle or person."""

    @abstractmethod
    def plan_of(self, obstacle_id: str) -> ObstaclePlan | None:
        """The plan of the obstacle in the world now, or None when no obstacle has the id."""

    @abstractmethod
    def remove(self, obstacle_id: str) -> None:
        """Raises UnknownObstacleError when no obstacle has the id."""
