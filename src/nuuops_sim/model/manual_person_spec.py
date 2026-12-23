import math
from dataclasses import dataclass

# Fixture values of the Follow Me rehearsal. They are not LD-90 measurements.
DEFAULT_LEG_RADIUS_MM = 55.0
DEFAULT_LEG_SPACING_MM = 240.0
DEFAULT_STEP_LENGTH_MM = 300.0
DEFAULT_WALKING_SPEED_MM_S = 400.0


@dataclass(frozen=True, slots=True)
class ManualPersonSpec:
    """Size and gait of the person that the arrow keys walk.

    The body circle is what collides. The two leg circles are what the laser sees.
    """

    body_radius_mm: float
    leg_radius_mm: float = DEFAULT_LEG_RADIUS_MM
    leg_spacing_mm: float = DEFAULT_LEG_SPACING_MM
    step_length_mm: float = DEFAULT_STEP_LENGTH_MM
    walking_speed_mm_s: float = DEFAULT_WALKING_SPEED_MM_S

    def __post_init__(self) -> None:
        sizes = {
            "body_radius_mm": self.body_radius_mm,
            "leg_radius_mm": self.leg_radius_mm,
            "leg_spacing_mm": self.leg_spacing_mm,
            "step_length_mm": self.step_length_mm,
            "walking_speed_mm_s": self.walking_speed_mm_s,
        }
        for name, size in sizes.items():
            if size <= 0.0:
                msg = f"{name} must be positive"
                raise ValueError(msg)
        if self.leg_spacing_mm < 2.0 * self.leg_radius_mm:
            msg = "leg_spacing_mm must keep the two leg circles apart"
            raise ValueError(msg)
        if self.foot_reach_mm + self.leg_radius_mm > self.body_radius_mm:
            # Only the body circle is checked against walls, so a leg outside it could
            # stand in a wall.
            msg = "the legs at full step must stay inside the body circle"
            raise ValueError(msg)

    @property
    def foot_reach_mm(self) -> float:
        """Largest distance from the body centre to a foot centre: half a step ahead or behind."""
        return math.hypot(self.step_length_mm / 2.0, self.leg_spacing_mm / 2.0)
