import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model import LaserSpec, Pose
from nuuops_sim.port import SensorPort


class LaserHitMapper:
    """Laser hits in the map frame, for planning around what the static map does not hold."""

    def __init__(self, sensors: SensorPort, lasers: tuple[LaserSpec, ...]) -> None:
        self._sensors = sensors
        self._lasers = lasers

    def world_hits_mm(self, pose: Pose) -> NDArray[np.float64]:
        """Shape (N, 2). Empty before the first scan: no scan means no known obstacle."""
        robot_hits_mm = self.robot_hits_mm()
        heading_rad = np.radians(pose.heading_deg)
        cosine, sine = np.cos(heading_rad), np.sin(heading_rad)
        return np.column_stack(
            [
                pose.x_mm + robot_hits_mm[:, 0] * cosine - robot_hits_mm[:, 1] * sine,
                pose.y_mm + robot_hits_mm[:, 0] * sine + robot_hits_mm[:, 1] * cosine,
            ]
        )

    def robot_hits_mm(self) -> NDArray[np.float64]:
        """Shape (N, 2) in the robot frame, x ahead. Empty before the first scan."""
        hit_groups = [self._laser_hits_mm(laser) for laser in self._lasers]
        return np.vstack([np.empty((0, 2)), *hit_groups])

    def _laser_hits_mm(self, laser: LaserSpec) -> NDArray[np.float64]:
        try:
            scan = self._sensors.latest_scan(laser.name)
        except RuntimeError:
            return np.empty((0, 2))
        is_hit = scan.ranges_mm < laser.max_range_mm
        # Scan angles already include the mount heading, only the mount position is added.
        angles_rad = np.radians(scan.angles_deg[is_hit])
        ranges_mm = scan.ranges_mm[is_hit]
        return np.column_stack(
            [
                laser.mount_x_mm + ranges_mm * np.cos(angles_rad),
                laser.mount_y_mm + ranges_mm * np.sin(angles_rad),
            ]
        )
