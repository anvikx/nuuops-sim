from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class SpeedRamp:
    """A distance that grows in a straight line from SlowSpeed to FastSpeed, flat outside.

    The ARAM front padding and side clearance settings both follow this rule.
    """

    at_slow_speed_mm: float
    at_fast_speed_mm: float
    slow_speed_mm_s: float
    fast_speed_mm_s: float

    def __post_init__(self) -> None:
        if not 0 < self.slow_speed_mm_s < self.fast_speed_mm_s:
            msg = "speeds must satisfy 0 < slow_speed_mm_s < fast_speed_mm_s"
            raise ValueError(msg)
        if not 0 <= self.at_slow_speed_mm <= self.at_fast_speed_mm:
            msg = "distances must satisfy 0 <= at_slow_speed_mm <= at_fast_speed_mm"
            raise ValueError(msg)

    @property
    def slope_s(self) -> float:
        """Millimetres of growth per mm/s of speed inside the ramp."""
        return (self.at_fast_speed_mm - self.at_slow_speed_mm) / (
            self.fast_speed_mm_s - self.slow_speed_mm_s
        )

    def at(self, speed_mm_s: float) -> float:
        clamped_mm_s = min(max(speed_mm_s, self.slow_speed_mm_s), self.fast_speed_mm_s)
        return self.at_slow_speed_mm + self.slope_s * (clamped_mm_s - self.slow_speed_mm_s)
