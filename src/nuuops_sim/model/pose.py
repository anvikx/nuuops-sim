import math
from dataclasses import dataclass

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
