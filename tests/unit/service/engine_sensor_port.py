from collections.abc import Callable, Sequence

from nuuops_sim.model import Detection, LaserScan, LocalizationEstimate, Pose
from nuuops_sim.port import SensorPort, SimEnginePort

ScanSource = Callable[[str, Pose], LaserScan]


class EngineSensorPort(SensorPort):
    """Perfect localization from the engine true pose. Scans come from the given source."""

    def __init__(self, engine: SimEnginePort, scan_source: ScanSource) -> None:
        self._engine = engine
        self._scan_source = scan_source

    def latest_scan(self, laser_name: str) -> LaserScan:
        return self._scan_source(laser_name, self._engine.true_pose())

    def localization(self) -> LocalizationEstimate:
        return LocalizationEstimate(self._engine.true_pose(), 1.0, 0.0, 0.0)

    def detections(self) -> Sequence[Detection]:
        return ()
