from collections.abc import Sequence

import numpy as np

from nuuops_sim.model import Detection, LaserScan, LaserSpec, LocalizationEstimate, Pose
from nuuops_sim.port import SensorPort


class ScriptedSensorPort(SensorPort):
    """Scans and pose are set by the test, as the sensor step would set them."""

    def __init__(self, pose: Pose) -> None:
        self.pose = pose
        self.scans: dict[str, LaserScan] = {}

    def set_scan(
        self, laser: LaserSpec, stamp_us: int, angles_deg: list[float], ranges_mm: list[float]
    ) -> None:
        self.scans[laser.name] = LaserScan(
            laser.name, stamp_us, np.array(angles_deg), np.array(ranges_mm)
        )

    def latest_scan(self, laser_name: str) -> LaserScan:
        if laser_name not in self.scans:
            msg = f"laser {laser_name} has no scan yet"
            raise RuntimeError(msg)
        return self.scans[laser_name]

    def localization(self) -> LocalizationEstimate:
        return LocalizationEstimate(
            pose=self.pose, score=1.0, position_uncertainty_mm=0.0, heading_uncertainty_deg=0.0
        )

    def detections(self) -> Sequence[Detection]:
        return ()
