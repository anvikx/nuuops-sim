from dataclasses import dataclass

from nuuops_sim.model.obstacle_shape import ObstacleShape


@dataclass(frozen=True, slots=True)
class ObstaclePose:
    obstacle_id: str
    x_mm: float
    y_mm: float
    heading_deg: float
    shape: ObstacleShape
