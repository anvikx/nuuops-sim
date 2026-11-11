import math
from itertools import pairwise

import numpy as np

from nuuops_sim.model import Pose
from nuuops_sim.model.angle import wrap_deg
from nuuops_sim.service.planned_path import PlannedPath

# Assumed. Below the 70 mm PlanRes cell, so each turn of the grid path is placed within a cell.
TURN_SAMPLE_STEP_MM = 50.0


class PathCursor:
    """Locates a position on a polyline path, in arc length from the path start."""

    def __init__(self, path: PlannedPath) -> None:
        if not path.waypoints_mm:
            msg = "path has no waypoints"
            raise ValueError(msg)
        self._points_mm = path.waypoints_mm
        self._arc_at_point_mm = _cumulative_arc_mm(self._points_mm)

    def remaining_mm(self, x_mm: float, y_mm: float) -> float:
        """Arc left to the path end, but never less than the straight gap to the end.

        Previously a robot past the end got 0: the follower braked to a halt 100 mm off the goal
        and the progress timer saw no progress until SecsToFail. On the path the arc is never
        shorter than the gap, so only an overshoot changes.
        """
        arc_left_mm = self._arc_at_point_mm[-1] - self._closest_arc_mm(x_mm, y_mm)
        end_x_mm, end_y_mm = self._points_mm[-1]
        return max(arc_left_mm, math.hypot(end_x_mm - x_mm, end_y_mm - y_mm))

    def point_ahead_mm(self, x_mm: float, y_mm: float, distance_mm: float) -> tuple[float, float]:
        """Point on the path `distance_mm` past the closest point, clamped to the path end."""
        arc_mm = min(self._closest_arc_mm(x_mm, y_mm) + distance_mm, self._arc_at_point_mm[-1])
        return self._point_at_arc_mm(arc_mm)

    def turns_ahead_deg(
        self, pose: Pose, span_mm: float, horizon_mm: float
    ) -> tuple[tuple[float, float], ...]:
        """(arc from the closest point, turn) at each sample point within horizon_mm, left positive.

        The turn at a point is the bearing change from the chord that ends there to the chord
        that starts there, each span_mm long. Over the span the 45 degree steps of a grid path
        average out. Within span_mm of the robot the back chord would start behind it, so the
        robot heading takes its place: that is the heading the robot comes in with.
        """
        closest_mm = self._closest_arc_mm(pose.x_mm, pose.y_mm)
        path_end_mm = self._arc_at_point_mm[-1]
        end_mm = min(closest_mm + horizon_mm, path_end_mm)
        turns_deg = []
        for sample_mm in np.arange(closest_mm + TURN_SAMPLE_STEP_MM, end_mm, TURN_SAMPLE_STEP_MM):
            at_mm = float(sample_mm)
            at = self._point_at_arc_mm(at_mm)
            front = self._point_at_arc_mm(min(at_mm + span_mm, path_end_mm))
            back_mm = at_mm - span_mm
            back_deg = (
                pose.heading_deg
                if back_mm < closest_mm
                else _bearing_deg(self._point_at_arc_mm(back_mm), at)
            )
            turns_deg.append((at_mm - closest_mm, wrap_deg(_bearing_deg(at, front) - back_deg)))
        return tuple(turns_deg)

    def _closest_arc_mm(self, x_mm: float, y_mm: float) -> float:
        best_gap_mm = math.inf
        best_arc_mm = 0.0
        for index in range(len(self._points_mm) - 1):
            arc_mm, gap_mm = self._project(index, x_mm, y_mm)
            if gap_mm < best_gap_mm:
                best_gap_mm = gap_mm
                best_arc_mm = arc_mm
        return best_arc_mm

    def _project(self, segment_index: int, x_mm: float, y_mm: float) -> tuple[float, float]:
        start_x_mm, start_y_mm = self._points_mm[segment_index]
        end_x_mm, end_y_mm = self._points_mm[segment_index + 1]
        delta_x_mm = end_x_mm - start_x_mm
        delta_y_mm = end_y_mm - start_y_mm
        length_mm = math.hypot(delta_x_mm, delta_y_mm)
        if length_mm == 0.0:
            return self._arc_at_point_mm[segment_index], math.hypot(
                x_mm - start_x_mm, y_mm - start_y_mm
            )
        along_mm = ((x_mm - start_x_mm) * delta_x_mm + (y_mm - start_y_mm) * delta_y_mm) / length_mm
        along_mm = min(max(along_mm, 0.0), length_mm)
        foot_x_mm = start_x_mm + delta_x_mm * along_mm / length_mm
        foot_y_mm = start_y_mm + delta_y_mm * along_mm / length_mm
        return self._arc_at_point_mm[segment_index] + along_mm, math.hypot(
            x_mm - foot_x_mm, y_mm - foot_y_mm
        )

    def _point_at_arc_mm(self, arc_mm: float) -> tuple[float, float]:
        for index in range(len(self._points_mm) - 1):
            segment_end_mm = self._arc_at_point_mm[index + 1]
            if arc_mm > segment_end_mm:
                continue
            segment_start_mm = self._arc_at_point_mm[index]
            span_mm = segment_end_mm - segment_start_mm
            fraction = 0.0 if span_mm == 0.0 else (arc_mm - segment_start_mm) / span_mm
            start_x_mm, start_y_mm = self._points_mm[index]
            end_x_mm, end_y_mm = self._points_mm[index + 1]
            return (
                start_x_mm + (end_x_mm - start_x_mm) * fraction,
                start_y_mm + (end_y_mm - start_y_mm) * fraction,
            )
        return self._points_mm[-1]


def _cumulative_arc_mm(points_mm: tuple[tuple[float, float], ...]) -> tuple[float, ...]:
    arcs_mm = [0.0]
    for (start_x_mm, start_y_mm), (end_x_mm, end_y_mm) in pairwise(points_mm):
        arcs_mm.append(arcs_mm[-1] + math.hypot(end_x_mm - start_x_mm, end_y_mm - start_y_mm))
    return tuple(arcs_mm)


def _bearing_deg(start_mm: tuple[float, float], end_mm: tuple[float, float]) -> float:
    return math.degrees(math.atan2(end_mm[1] - start_mm[1], end_mm[0] - start_mm[0]))
