import math
from dataclasses import dataclass

# Set so that the simulated scans come near one lab recording of 2026-12-29: 9 walks, 1158
# scans. The legs in it were about 150 mm wide, uneven, and 210 to 420 mm apart. The visible
# depth of a leg stays about a third lower than in the recording. The values are not
# measurements of one person's body.
DEFAULT_LEG_LENGTH_MM = 170.0
DEFAULT_LEG_WIDTH_MM = 140.0
DEFAULT_LEG_SIZE_VARIATION = 0.08
DEFAULT_LEG_UNEVENNESS = 0.08
DEFAULT_LEG_SPACING_MM = 210.0
DEFAULT_LEG_SPACING_VARIATION_MM = 20.0
DEFAULT_STEP_LENGTH_MM = 370.0
DEFAULT_STEP_LENGTH_VARIATION_MM = 80.0
DEFAULT_MIN_FOOT_GAP_MM = 105.0
# The speed at the start of a run. The window buttons change it.
DEFAULT_WALKING_SPEED_MM_S = 400.0
# The size of the body itself, assumed. The body circle is larger, to hold a full step.
DEFAULT_CONTACT_RADIUS_MM = 250.0


@dataclass(frozen=True, slots=True)
class ManualPersonSpec:
    """Size and gait of the person that the arrow keys walk.

    The body circle is the room that the person needs to stand and to step. The robot
    touches the person at the smaller contact circle or at a leg. The two uneven leg
    outlines are what the laser sees. A leg is an oval with its length along the foot. A
    variation is the largest difference from the nominal value, up or down.
    """

    body_radius_mm: float
    leg_length_mm: float = DEFAULT_LEG_LENGTH_MM
    leg_width_mm: float = DEFAULT_LEG_WIDTH_MM
    leg_size_variation: float = DEFAULT_LEG_SIZE_VARIATION
    leg_unevenness: float = DEFAULT_LEG_UNEVENNESS
    leg_spacing_mm: float = DEFAULT_LEG_SPACING_MM
    leg_spacing_variation_mm: float = DEFAULT_LEG_SPACING_VARIATION_MM
    step_length_mm: float = DEFAULT_STEP_LENGTH_MM
    step_length_variation_mm: float = DEFAULT_STEP_LENGTH_VARIATION_MM
    min_foot_gap_mm: float = DEFAULT_MIN_FOOT_GAP_MM
    walking_speed_mm_s: float = DEFAULT_WALKING_SPEED_MM_S
    contact_radius_mm: float = DEFAULT_CONTACT_RADIUS_MM

    def __post_init__(self) -> None:
        self._require_positive_sizes()
        self._require_variations_in_range()
        if self.leg_spacing_mm < 2.0 * self.min_foot_gap_mm:
            # A stop puts one foot after the other on its place. With less spacing, a foot
            # could stand too near both places.
            msg = "leg_spacing_mm must be two times min_foot_gap_mm or more"
            raise ValueError(msg)
        if self.foot_reach_mm + self.leg_outer_radius_mm > self.body_radius_mm:
            # Only the body circle is checked against walls, so a leg outside it could
            # stand in a wall.
            msg = "the legs at full step must stay inside the body circle"
            raise ValueError(msg)

    @property
    def foot_reach_mm(self) -> float:
        """Largest distance from the body centre to a foot centre: half the longest step."""
        return math.hypot(
            (self.step_length_mm + self.step_length_variation_mm) / 2.0,
            (self.leg_spacing_mm + self.leg_spacing_variation_mm) / 2.0,
        )

    @property
    def leg_outer_radius_mm(self) -> float:
        """Largest distance from a foot centre to the outline of the leg."""
        half_size_mm = max(self.leg_length_mm, self.leg_width_mm) / 2.0
        return half_size_mm * (1.0 + self.leg_size_variation) * (1.0 + self.leg_unevenness)

    def _require_positive_sizes(self) -> None:
        sizes = {
            "body_radius_mm": self.body_radius_mm,
            "leg_length_mm": self.leg_length_mm,
            "leg_width_mm": self.leg_width_mm,
            "leg_spacing_mm": self.leg_spacing_mm,
            "step_length_mm": self.step_length_mm,
            "min_foot_gap_mm": self.min_foot_gap_mm,
            "walking_speed_mm_s": self.walking_speed_mm_s,
            "contact_radius_mm": self.contact_radius_mm,
        }
        for name, size in sizes.items():
            if size <= 0.0:
                msg = f"{name} must be positive"
                raise ValueError(msg)

    def _require_variations_in_range(self) -> None:
        limit_by_variation = {
            "leg_size_variation": (self.leg_size_variation, 1.0),
            "leg_unevenness": (self.leg_unevenness, 1.0),
            "leg_spacing_variation_mm": (self.leg_spacing_variation_mm, self.leg_spacing_mm),
            "step_length_variation_mm": (self.step_length_variation_mm, self.step_length_mm),
        }
        for name, (variation, limit) in limit_by_variation.items():
            if not 0.0 <= variation < limit:
                msg = f"{name} must be from 0 to less than {limit}"
                raise ValueError(msg)
