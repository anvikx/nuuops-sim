import math

import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model import LaserScan, LaserSpec, LocalizationEstimate, Pose
from nuuops_sim.service.static_map_ray_caster import StaticMapRayCaster

# All tuning values below are assumed until calibration against recorded robot data (T081).
# The real robot reports about 0.4 at its dock and 0.99 in open space.
ASSUMED_MATCH_TOLERANCE_MM = 150.0
ASSUMED_TIME_CONSTANT_S = 1.0
ASSUMED_MAX_POSITION_UNCERTAINTY_MM = 200.0
ASSUMED_MAX_HEADING_UNCERTAINTY_DEG = 5.0

# A noisy hit can land just under max range, so only clearly short beams count as hits.
MAX_RANGE_MARGIN_MM = 1.0
HOLD_TOLERANCE_S = 1e-9
MIN_SCORE = 0.0
MAX_SCORE = 1.0


def _wrap_deg_array(angles_deg: NDArray[np.float64]) -> NDArray[np.float64]:
    return (angles_deg + 180.0) % 360.0 - 180.0


class LocalizationScoreModel:
    """Fraction of valid beams that match the static map, smoothed over virtual time.

    People and featureless corridors lower the score with no special case: a person puts a
    short range where the map expects a far wall, a corridor leaves few valid beams.
    A beam is valid when it hits something and is outside the laser ignore sectors. A
    dropped beam reads max range, so dropout does not lower the score. With no valid beam
    the raw score is 0, the robot sees nothing it can match (a blind laser).
    """

    def __init__(
        self,
        ray_caster: StaticMapRayCaster,
        match_tolerance_mm: float = ASSUMED_MATCH_TOLERANCE_MM,
        time_constant_s: float = ASSUMED_TIME_CONSTANT_S,
        max_position_uncertainty_mm: float = ASSUMED_MAX_POSITION_UNCERTAINTY_MM,
        max_heading_uncertainty_deg: float = ASSUMED_MAX_HEADING_UNCERTAINTY_DEG,
    ) -> None:
        if match_tolerance_mm <= 0 or time_constant_s <= 0:
            msg = "match_tolerance_mm and time_constant_s must be positive"
            raise ValueError(msg)
        self._ray_caster = ray_caster
        self._match_tolerance_mm = match_tolerance_mm
        self._time_constant_s = time_constant_s
        self._max_position_uncertainty_mm = max_position_uncertainty_mm
        self._max_heading_uncertainty_deg = max_heading_uncertainty_deg
        self._smoothed_score: float | None = None
        self._forced_score = 0.0
        self._forced_remaining_s = 0.0

    @property
    def is_forced(self) -> bool:
        return self._forced_remaining_s > HOLD_TOLERANCE_S

    def force_score(self, score: float, hold_s: float) -> None:
        if not MIN_SCORE <= score <= MAX_SCORE:
            msg = f"score must be in [0, 1], got {score}"
            raise ValueError(msg)
        if hold_s <= 0:
            msg = f"hold_s must be positive, got {hold_s}"
            raise ValueError(msg)
        self._forced_score = score
        self._forced_remaining_s = hold_s

    def update(self, scan: LaserScan, laser: LaserSpec, pose: Pose, dt_s: float) -> None:
        raw_score = self._raw_score(scan, laser, pose)
        if self._smoothed_score is None:
            self._smoothed_score = raw_score
        else:
            # Keeps tracking during a forced hold, so release lands on the computed score
            # of that moment and not on a stale value from before the fault.
            weight = 1.0 - math.exp(-dt_s / self._time_constant_s)
            self._smoothed_score += weight * (raw_score - self._smoothed_score)
        self._forced_remaining_s = max(0.0, self._forced_remaining_s - dt_s)

    def estimate(self, pose: Pose) -> LocalizationEstimate:
        if self._smoothed_score is None:
            msg = "no scan has been scored yet"
            raise RuntimeError(msg)
        score = self._smoothed_score
        if self.is_forced:
            score = self._forced_score
        lost = MAX_SCORE - score
        return LocalizationEstimate(
            pose=pose,
            score=score,
            position_uncertainty_mm=lost * self._max_position_uncertainty_mm,
            heading_uncertainty_deg=lost * self._max_heading_uncertainty_deg,
        )

    def _raw_score(self, scan: LaserScan, laser: LaserSpec, pose: Pose) -> float:
        heading_rad = math.radians(pose.heading_deg)
        cosine = math.cos(heading_rad)
        sine = math.sin(heading_rad)
        origin_x_mm = pose.x_mm + cosine * laser.mount_x_mm - sine * laser.mount_y_mm
        origin_y_mm = pose.y_mm + sine * laser.mount_x_mm + cosine * laser.mount_y_mm
        expected_mm = self._ray_caster.cast(
            origin_x_mm,
            origin_y_mm,
            scan.angles_deg + pose.heading_deg,
            laser.max_range_mm,
        )
        is_valid = (scan.ranges_mm < laser.max_range_mm - MAX_RANGE_MARGIN_MM) & ~self._is_ignored(
            scan.angles_deg, laser
        )
        if not is_valid.any():
            return MIN_SCORE
        is_match = np.abs(scan.ranges_mm - expected_mm) <= self._match_tolerance_mm
        return float(np.mean(is_match[is_valid]))

    def _is_ignored(self, angles_deg: NDArray[np.float64], laser: LaserSpec) -> NDArray[np.bool_]:
        laser_frame_deg = _wrap_deg_array(angles_deg - laser.mount_heading_deg)
        is_ignored = np.zeros(angles_deg.shape, dtype=np.bool_)
        for start_deg, end_deg in laser.ignored_sectors_deg:
            is_inside = (laser_frame_deg >= min(start_deg, end_deg)) & (
                laser_frame_deg <= max(start_deg, end_deg)
            )
            is_ignored |= is_inside
        return is_ignored
