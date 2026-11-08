from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class Twist:
    linear_mm_s: float
    angular_deg_s: float
