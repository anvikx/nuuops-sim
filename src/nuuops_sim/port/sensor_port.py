from abc import ABC, abstractmethod
from collections.abc import Sequence

from nuuops_sim.model import Detection, LaserScan, LocalizationEstimate


class SensorPort(ABC):
    """Read-only sensor data as the robot would see it."""

    @abstractmethod
    def latest_scan(self, laser_name: str) -> LaserScan:
        """Newest scan of the named laser; raises KeyError for an unknown name."""

    @abstractmethod
    def localization(self) -> LocalizationEstimate: ...

    @abstractmethod
    def detections(self) -> Sequence[Detection]:
        """Current camera detections; empty when nobody is seen."""

    def active_fault_names(self) -> tuple[str, ...]:
        """Faults held on sensing now. Not abstract: a source without faults has none."""
        return ()
