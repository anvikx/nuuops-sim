import math

import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model import RobotBodySpec, Twist
from nuuops_sim.service.speed_ramp import SpeedRamp

# Assumed: the ARAM local planner step is not published. Half a map point cell, so no point
# cell fits between two checked poses.
SAMPLE_STEP_MM = 50.0
# Rounding of the pose samples. Driving parallel to a wall must not count as closing in.
TOLERANCE_MM = 1.0
# Below this the arc is a straight line, and the arc formulas divide by almost zero.
STRAIGHT_CURVATURE_PER_MM = 1e-9


class FootprintSweep:
    """Checks that a drive arc keeps the footprint, plus the side clearance, off every laser hit.

    The ARAM global planner takes the robot as a circle of half the width (map
    UseRadiusForPlan false), so a path can pass a point closer than the rectangle needs. The
    real local path planner checks the rectangle and SideClearanceAtSlowSpeed/FastSpeed against
    the lasers. The same clearance applies at the front and back: turns swing the corners.

    A hit already inside the clearance must not get closer, so a robot that starts near a
    wall can still drive away from it. A turn in place swings the corners, so it is checked too.
    """

    def __init__(self, body: RobotBodySpec, side_clearance: SpeedRamp) -> None:
        self._half_length_mm = body.footprint_length_mm / 2.0
        self._half_width_mm = body.footprint_width_mm / 2.0
        self._corner_radius_mm = math.hypot(self._half_length_mm, self._half_width_mm)
        self._side_clearance = side_clearance

    def is_clear(self, hits_mm: NDArray[np.float64], twist: Twist, distance_mm: float) -> bool:
        """hits_mm is (N, 2) in the robot frame, x ahead. The arc runs distance_mm forward."""
        if twist.linear_mm_s <= 0.0:
            msg = f"twist.linear_mm_s must be positive, got {twist.linear_mm_s}"
            raise ValueError(msg)
        if distance_mm <= 0.0:
            return True

        clearance_mm = self._side_clearance.at(twist.linear_mm_s)
        return self._keeps_clear(hits_mm, _arc_poses(twist, distance_mm), clearance_mm)

    def is_turn_clear(self, hits_mm: NDArray[np.float64], turn_deg: float) -> bool:
        """The robot turns in place by turn_deg, left positive. hits_mm as for is_clear."""
        if turn_deg == 0.0:
            return True

        # The corners move fastest, so they set the step.
        turn_rad = math.radians(turn_deg)
        sample_count = math.ceil(abs(turn_rad) * self._corner_radius_mm / SAMPLE_STEP_MM)
        headings_rad = np.linspace(turn_rad / sample_count, turn_rad, sample_count)
        poses = np.column_stack(
            [np.zeros_like(headings_rad), np.zeros_like(headings_rad), headings_rad]
        )
        return self._keeps_clear(hits_mm, poses, self._side_clearance.at_slow_speed_mm)

    def _keeps_clear(
        self, hits_mm: NDArray[np.float64], poses: NDArray[np.float64], clearance_mm: float
    ) -> bool:
        if len(hits_mm) == 0:
            return True

        allowed_mm = np.minimum(clearance_mm, self._gap_mm(hits_mm)) - TOLERANCE_MM
        along_mm = self._gap_mm(_in_pose_frames(hits_mm, poses))
        return bool((along_mm >= allowed_mm).all())

    def _gap_mm(self, local_mm: NDArray[np.float64]) -> NDArray[np.float64]:
        """Distance from each hit to the rectangle, 0 inside it."""
        outside_x_mm = np.maximum(np.abs(local_mm[..., 0]) - self._half_length_mm, 0.0)
        outside_y_mm = np.maximum(np.abs(local_mm[..., 1]) - self._half_width_mm, 0.0)
        return np.asarray(np.hypot(outside_x_mm, outside_y_mm))


def _arc_poses(twist: Twist, distance_mm: float) -> NDArray[np.float64]:
    """(S, 3) poses x, y, heading in radians along the arc, start pose excluded."""
    sample_count = math.ceil(distance_mm / SAMPLE_STEP_MM)
    arc_mm = np.linspace(distance_mm / sample_count, distance_mm, sample_count)
    curvature_per_mm = math.radians(twist.angular_deg_s) / twist.linear_mm_s
    headings_rad = curvature_per_mm * arc_mm
    if abs(curvature_per_mm) < STRAIGHT_CURVATURE_PER_MM:
        return np.column_stack([arc_mm, np.zeros_like(arc_mm), headings_rad])

    x_mm = np.sin(headings_rad) / curvature_per_mm
    y_mm = (1.0 - np.cos(headings_rad)) / curvature_per_mm
    return np.column_stack([x_mm, y_mm, headings_rad])


def _in_pose_frames(
    hits_mm: NDArray[np.float64], poses: NDArray[np.float64]
) -> NDArray[np.float64]:
    """(S, N, 2) hits seen from each of the S poses."""
    offsets_mm = hits_mm[np.newaxis, :, :] - poses[:, np.newaxis, :2]
    cosine = np.cos(poses[:, 2])[:, np.newaxis]
    sine = np.sin(poses[:, 2])[:, np.newaxis]
    ahead_mm = offsets_mm[..., 0] * cosine + offsets_mm[..., 1] * sine
    aside_mm = -offsets_mm[..., 0] * sine + offsets_mm[..., 1] * cosine
    return np.stack([ahead_mm, aside_mm], axis=-1)
