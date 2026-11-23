import math

import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model import MAP_POINT_CELL_MM, Pose, RobotBodySpec, WorldModel

HALF_POINT_CELL_MM = MAP_POINT_CELL_MM / 2


class MapReverseRoom:
    """How far the robot can back straight up before the static map comes too close.

    The LD-90 lasers face forward and see nothing behind the robot, so the map is the only stop
    for a doTask move with a negative distance. Boxes, carts and people are not on the map and
    are not seen. The strip behind the robot is as wide as the footprint plus the side clearance,
    the same as the forward laser strip, so a wall beside the body already inside the clearance
    leaves no room. A point cell is taken as a square turned with the robot: at a slant heading
    a corner can reach up to 21 mm further, which the end clearance covers.
    """

    def __init__(
        self,
        world: WorldModel,
        body: RobotBodySpec,
        *,
        end_clearance_mm: float,
        side_clearance_mm: float,
    ) -> None:
        if end_clearance_mm < 0 or side_clearance_mm < 0:
            msg = (
                f"clearances must be >= 0, got end {end_clearance_mm} and side {side_clearance_mm}"
            )
            raise ValueError(msg)
        self._segments_mm = world.line_segments_mm
        self._points_mm = world.points_mm
        self._half_length_mm = body.footprint_length_mm / 2.0
        self._strip_half_width_mm = body.footprint_width_mm / 2.0 + side_clearance_mm
        self._end_clearance_mm = end_clearance_mm

    def room_mm(self, pose: Pose) -> float:
        """Distance the robot can still back up from pose. inf when no map part is behind it."""
        behind_mm = min(self._nearest_segment_mm(pose), self._nearest_point_mm(pose))
        if math.isinf(behind_mm):
            return math.inf
        return max(0.0, behind_mm - self._half_length_mm - self._end_clearance_mm)

    def _nearest_point_mm(self, pose: Pose) -> float:
        back_mm, aside_mm = _back_frame(self._points_mm, pose)
        is_in_strip = (back_mm + HALF_POINT_CELL_MM > 0.0) & (
            np.abs(aside_mm) <= self._strip_half_width_mm + HALF_POINT_CELL_MM
        )
        if not is_in_strip.any():
            return math.inf
        return max(0.0, float((back_mm[is_in_strip] - HALF_POINT_CELL_MM).min()))

    def _nearest_segment_mm(self, pose: Pose) -> float:
        """Nearest part of a wall that lies in the strip and behind the robot centre.

        A wall is straight, so its distance behind is linear along it: the nearest part is one
        end of the piece cut by the strip edges and the line through the robot centre.
        """
        start_back_mm, start_aside_mm = _back_frame(self._segments_mm[:, :2], pose)
        end_back_mm, end_aside_mm = _back_frame(self._segments_mm[:, 2:], pose)
        delta_back_mm = end_back_mm - start_back_mm

        half_width_mm = self._strip_half_width_mm
        aside_low, aside_high = _slab(
            start_aside_mm, end_aside_mm - start_aside_mm, -half_width_mm, half_width_mm
        )
        back_low, back_high = _slab(start_back_mm, delta_back_mm, 0.0, math.inf)
        piece_start = np.maximum.reduce([np.zeros_like(aside_low), aside_low, back_low])
        piece_end = np.minimum.reduce([np.ones_like(aside_high), aside_high, back_high])
        is_cut = piece_start <= piece_end
        if not is_cut.any():
            return math.inf

        start_mm = start_back_mm[is_cut] + piece_start[is_cut] * delta_back_mm[is_cut]
        end_mm = start_back_mm[is_cut] + piece_end[is_cut] * delta_back_mm[is_cut]
        return float(np.minimum(start_mm, end_mm).min())


def _back_frame(
    points_mm: NDArray[np.float64], pose: Pose
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Each point as distance behind the robot centre and distance to its left."""
    heading_rad = math.radians(pose.heading_deg)
    cosine = math.cos(heading_rad)
    sine = math.sin(heading_rad)
    offset_x_mm = points_mm[:, 0] - pose.x_mm
    offset_y_mm = points_mm[:, 1] - pose.y_mm
    back_mm = -(offset_x_mm * cosine + offset_y_mm * sine)
    aside_mm = -offset_x_mm * sine + offset_y_mm * cosine
    return back_mm, aside_mm


def _slab(
    start: NDArray[np.float64], delta: NDArray[np.float64], low: float, high: float
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Range of t where low <= start + t * delta <= high. Empty gives a low above the high.

    Example: start 0, delta 10, low 2, high 4 gives t 0.2 to 0.4.
    """
    is_level = delta == 0.0
    safe_delta = np.where(is_level, 1.0, delta)
    to_low = (low - start) / safe_delta
    to_high = (high - start) / safe_delta
    is_level_inside = is_level & (start >= low) & (start <= high)
    t_low = np.where(
        is_level, np.where(is_level_inside, -np.inf, np.inf), np.minimum(to_low, to_high)
    )
    t_high = np.where(
        is_level, np.where(is_level_inside, np.inf, -np.inf), np.maximum(to_low, to_high)
    )
    return t_low, t_high
