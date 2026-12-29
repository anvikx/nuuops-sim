from dataclasses import dataclass

MIN_OUTLINE_POINT_COUNT = 3


@dataclass(frozen=True, slots=True)
class OutlineShape:
    """Uneven closed outline, given by its distance from the pose point in each direction.

    The directions are evenly spaced, counterclockwise, and the first one is the heading.
    With one distance for each direction the outline cannot cross itself. IR-SIM replaces
    an outline that crosses itself with its bounding box and only logs a warning.
    """

    radii_mm: tuple[float, ...]

    def __post_init__(self) -> None:
        if len(self.radii_mm) < MIN_OUTLINE_POINT_COUNT:
            msg = f"radii_mm must have {MIN_OUTLINE_POINT_COUNT} values or more"
            raise ValueError(msg)
        if min(self.radii_mm) <= 0:
            msg = f"radii_mm must be positive, got {min(self.radii_mm)}"
            raise ValueError(msg)

    @property
    def outer_radius_mm(self) -> float:
        """Radius of the circle about the pose point that holds the whole outline."""
        return max(self.radii_mm)
