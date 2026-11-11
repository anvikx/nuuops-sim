from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model.obstacle_pose import ObstaclePose
from nuuops_sim.model.pose import Pose
from nuuops_sim.model.rectangle_shape import RectangleShape


@dataclass(frozen=True, slots=True)
class BoxPlacement:
    """A box that stays where it is put until it is removed."""

    obstacle_id: str
    centre: Pose
    shape: RectangleShape

    def obstacle_pose(self) -> ObstaclePose:
        centre = self.centre
        return ObstaclePose(
            self.obstacle_id, centre.x_mm, centre.y_mm, centre.heading_deg, self.shape
        )

    def side_segments_mm(self) -> NDArray[np.float64]:
        """The four sides as x1, y1, x2, y2 rows, the wall format of WorldModel."""
        corners = self.shape.corners_mm(self.centre)
        return np.array(
            [(*corners[index - 1], *corners[index]) for index in range(len(corners))],
            dtype=np.float64,
        )
