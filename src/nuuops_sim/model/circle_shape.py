from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class CircleShape:
    radius_mm: float

    def __post_init__(self) -> None:
        if self.radius_mm <= 0:
            msg = f"radius_mm must be positive, got {self.radius_mm}"
            raise ValueError(msg)
