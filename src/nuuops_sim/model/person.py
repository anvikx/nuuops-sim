from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class Person:
    person_id: str
    x_mm: float
    y_mm: float
    velocity_x_mm_s: float
    velocity_y_mm_s: float
    radius_mm: float

    def __post_init__(self) -> None:
        if self.radius_mm <= 0:
            msg = f"radius_mm must be positive, got {self.radius_mm}"
            raise ValueError(msg)
