from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model.read_only_array import read_only_copy


@dataclass(frozen=True, slots=True, eq=False)
class LaserScan:
    laser_name: str
    stamp_us: int
    angles_deg: NDArray[np.float64]
    ranges_mm: NDArray[np.float64]

    def __post_init__(self) -> None:
        if self.angles_deg.shape != self.ranges_mm.shape:
            msg = f"angles {self.angles_deg.shape} and ranges {self.ranges_mm.shape} differ"
            raise ValueError(msg)
        object.__setattr__(self, "angles_deg", read_only_copy(self.angles_deg))
        object.__setattr__(self, "ranges_mm", read_only_copy(self.ranges_mm))
