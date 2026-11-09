from dataclasses import dataclass

from nuuops_sim.model.environment_reading import EnvironmentReading


@dataclass(frozen=True, slots=True)
class EnvironmentZone:
    name: str
    min_x_mm: float
    min_y_mm: float
    max_x_mm: float
    max_y_mm: float
    normal_levels: EnvironmentReading

    def contains(self, x_mm: float, y_mm: float) -> bool:
        return self.min_x_mm <= x_mm <= self.max_x_mm and self.min_y_mm <= y_mm <= self.max_y_mm
