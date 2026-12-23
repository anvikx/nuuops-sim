import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model.angle import wrap_deg


@dataclass(frozen=True, slots=True)
class Pose:
    x_mm: float
    y_mm: float
    heading_deg: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "heading_deg", wrap_deg(self.heading_deg))

    def distance_to(self, other: "Pose") -> float:
        return math.hypot(other.x_mm - self.x_mm, other.y_mm - self.y_mm)

    def to_map_mm(self, points_mm: NDArray[np.float64]) -> NDArray[np.float64]:
        """Robot frame points of shape (N, 2), x ahead, as map frame points in the same order."""
        heading_rad = math.radians(self.heading_deg)
        cosine = math.cos(heading_rad)
        sine = math.sin(heading_rad)
        return np.column_stack(
            [
                self.x_mm + points_mm[:, 0] * cosine - points_mm[:, 1] * sine,
                self.y_mm + points_mm[:, 0] * sine + points_mm[:, 1] * cosine,
            ]
        )
