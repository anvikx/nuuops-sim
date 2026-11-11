import math

import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model import CartPathEnd, CartPlan, ObstaclePose


class CartMotion:
    """Drives one cart along its path at the plan speed. It gives way to nothing.

    The cart starts at the first point. STOP holds it at the last point. LOOP drives on
    from the last point to the first and starts again.
    """

    def __init__(self, plan: CartPlan) -> None:
        self._plan = plan
        points_mm = np.asarray(plan.path_mm, dtype=np.float64)
        if plan.path_end is CartPathEnd.LOOP:
            points_mm = np.vstack((points_mm, points_mm[:1]))
        self._points_mm = _drop_repeated_points(points_mm)
        self._leg_lengths_mm = np.hypot(*np.diff(self._points_mm, axis=0).T)
        self._leg_ends_mm = np.cumsum(self._leg_lengths_mm)
        self._travelled_mm = 0.0

    @property
    def plan(self) -> CartPlan:
        return self._plan

    def step(self, dt_s: float) -> None:
        travelled_mm = self._travelled_mm + self._plan.speed_mm_s * dt_s
        path_length_mm = float(self._leg_ends_mm[-1])
        if self._plan.path_end is CartPathEnd.LOOP:
            self._travelled_mm = travelled_mm % path_length_mm
            return
        self._travelled_mm = min(travelled_mm, path_length_mm)

    def obstacle_pose(self) -> ObstaclePose:
        # side="right" puts a cart that is exactly on a corner on the next leg, so it
        # turns to the new heading at the corner. At the STOP end it stays on the last leg.
        last_leg = len(self._leg_ends_mm) - 1
        leg = min(
            int(np.searchsorted(self._leg_ends_mm, self._travelled_mm, side="right")), last_leg
        )
        leg_length_mm = float(self._leg_lengths_mm[leg])
        leg_start_mm = float(self._leg_ends_mm[leg]) - leg_length_mm
        fraction = (self._travelled_mm - leg_start_mm) / leg_length_mm
        start_mm, end_mm = self._points_mm[leg], self._points_mm[leg + 1]
        x_mm, y_mm = start_mm + (end_mm - start_mm) * fraction
        heading_deg = math.degrees(math.atan2(end_mm[1] - start_mm[1], end_mm[0] - start_mm[0]))
        return ObstaclePose(
            self._plan.obstacle_id, float(x_mm), float(y_mm), heading_deg, self._plan.shape
        )


def _drop_repeated_points(points_mm: NDArray[np.float64]) -> NDArray[np.float64]:
    # A repeated point gives a leg of zero length, which has no heading.
    is_new = np.ones(len(points_mm), dtype=np.bool_)
    is_new[1:] = np.any(np.diff(points_mm, axis=0) != 0, axis=1)
    return points_mm[is_new]
