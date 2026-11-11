import math
from dataclasses import dataclass

from nuuops_sim.model.pose import Pose


@dataclass(frozen=True, slots=True)
class RectangleShape:
    """Length lies along the heading, width across it."""

    length_mm: float
    width_mm: float

    def __post_init__(self) -> None:
        if self.length_mm <= 0 or self.width_mm <= 0:
            msg = f"length_mm and width_mm must be positive, got {self.length_mm}, {self.width_mm}"
            raise ValueError(msg)

    def corners_mm(self, centre: Pose) -> tuple[tuple[float, float], ...]:
        """The four corners in order around the edge, so each neighbour pair is one side."""
        heading_rad = math.radians(centre.heading_deg)
        along = (math.cos(heading_rad), math.sin(heading_rad))
        across = (-along[1], along[0])
        half_length_mm = self.length_mm / 2
        half_width_mm = self.width_mm / 2
        return tuple(
            (
                centre.x_mm + along[0] * along_mm + across[0] * across_mm,
                centre.y_mm + along[1] * along_mm + across[1] * across_mm,
            )
            for along_mm, across_mm in (
                (half_length_mm, half_width_mm),
                (-half_length_mm, half_width_mm),
                (-half_length_mm, -half_width_mm),
                (half_length_mm, -half_width_mm),
            )
        )
