import math

import numpy as np

from nuuops_sim.model import LaserScan, LaserSpec, RobotBodySpec


class CorridorObstacleFinder:
    """Nearest laser hit inside the strip the footprint sweeps when driving toward a bearing.

    side_clearance_mm widens the strip on each side, as a doTask move keeps its side clearance.
    """

    def __init__(self, body: RobotBodySpec, *, side_clearance_mm: float = 0.0) -> None:
        if side_clearance_mm < 0:
            msg = f"side_clearance_mm must be >= 0, got {side_clearance_mm}"
            raise ValueError(msg)
        self._half_width_mm = body.footprint_width_mm / 2.0 + side_clearance_mm
        self._half_length_mm = body.footprint_length_mm / 2.0

    def nearest_mm(self, scan: LaserScan, laser: LaserSpec, bearing_deg: float) -> float | None:
        """Gap between the footprint front edge and the nearest hit, None when the strip is clear.

        bearing_deg is the travel direction in the robot frame. Scan angles already include the
        laser mount heading, so only the mount position is added.
        """
        is_hit = scan.ranges_mm < laser.max_range_mm
        angles_rad = np.radians(scan.angles_deg[is_hit])
        ranges_mm = scan.ranges_mm[is_hit]
        hit_x_mm = laser.mount_x_mm + ranges_mm * np.cos(angles_rad)
        hit_y_mm = laser.mount_y_mm + ranges_mm * np.sin(angles_rad)

        bearing_rad = math.radians(bearing_deg)
        ahead_mm = hit_x_mm * math.cos(bearing_rad) + hit_y_mm * math.sin(bearing_rad)
        aside_mm = -hit_x_mm * math.sin(bearing_rad) + hit_y_mm * math.cos(bearing_rad)

        is_in_strip = (ahead_mm > 0.0) & (np.abs(aside_mm) <= self._half_width_mm)
        if not is_in_strip.any():
            return None
        return max(0.0, float(ahead_mm[is_in_strip].min()) - self._half_length_mm)
