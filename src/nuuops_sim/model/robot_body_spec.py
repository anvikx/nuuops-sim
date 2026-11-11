import math
from dataclasses import dataclass, fields

from nuuops_sim.model.laser_spec import LaserSpec


@dataclass(frozen=True, slots=True)
class RobotBodySpec:
    """Physical numbers the engine needs, with every value already known."""

    footprint_length_mm: float
    footprint_width_mm: float
    max_linear_velocity_mm_s: float
    max_reverse_velocity_mm_s: float
    max_angular_velocity_deg_s: float
    linear_acceleration_mm_s2: float
    angular_acceleration_deg_s2: float
    linear_deceleration_mm_s2: float
    angular_deceleration_deg_s2: float
    emergency_deceleration_mm_s2: float
    lasers: tuple[LaserSpec, ...]

    def __post_init__(self) -> None:
        for field in fields(self):
            value = getattr(self, field.name)
            if field.name != "lasers" and value <= 0:
                msg = f"{field.name} must be positive, got {value}"
                raise ValueError(msg)

    @property
    def circumscribed_radius_mm(self) -> float:
        """Half the footprint diagonal: the robot fits in this circle at any heading."""
        return math.hypot(self.footprint_length_mm, self.footprint_width_mm) / 2.0
