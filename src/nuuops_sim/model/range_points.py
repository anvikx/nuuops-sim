from dataclasses import dataclass
from typing import Self

import numpy as np
from numpy.typing import NDArray

POINT_COLUMNS = 2


@dataclass(frozen=True, slots=True, eq=False)
class RangePoints:
    """The hits of one scan of a range device, in the map frame, from the left beam to the right.

    points_mm has shape (N, 2) in whole millimetres. N is 0 when the device measured and
    no beam returned. The ARCL reply and the ArNetworking packet send these integers as
    they are, so both show the same points.
    """

    device_name: str
    stamp_us: int
    points_mm: NDArray[np.int64]

    def __post_init__(self) -> None:
        if self.points_mm.ndim != POINT_COLUMNS or self.points_mm.shape[1] != POINT_COLUMNS:
            msg = f"points_mm must have shape (N, 2), got shape {self.points_mm.shape}"
            raise ValueError(msg)
        # A copy, so a writable array held by the caller cannot change the value object.
        points_mm = np.array(self.points_mm, dtype=np.int64, copy=True)
        points_mm.flags.writeable = False
        object.__setattr__(self, "points_mm", points_mm)

    @classmethod
    def from_float_mm(cls, device_name: str, stamp_us: int, points_mm: NDArray[np.float64]) -> Self:
        """Rounds to whole millimetres, half to even. The only rounding on the scan path."""
        return cls(device_name, stamp_us, np.rint(points_mm).astype(np.int64))
