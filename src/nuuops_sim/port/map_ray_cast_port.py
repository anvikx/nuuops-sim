from abc import ABC, abstractmethod

import numpy as np
from numpy.typing import NDArray


class MapRayCastPort(ABC):
    """Laser ranges on the fixed map of one world: walls and points, never people."""

    @abstractmethod
    def cast(
        self,
        origin_x_mm: float,
        origin_y_mm: float,
        beam_angles_deg: NDArray[np.float64],
        max_range_mm: float,
    ) -> NDArray[np.float64]:
        """Range in mm per beam, max_range_mm where nothing is hit.

        Angles are in the map frame and must be evenly spaced.
        """
