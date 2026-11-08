from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class PlannedPath:
    waypoints_mm: tuple[tuple[float, float], ...]
    length_mm: float
