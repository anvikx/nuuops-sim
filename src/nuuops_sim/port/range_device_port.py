from abc import ABC, abstractmethod

from nuuops_sim.model import RangePoints


class RangeDevicePort(ABC):
    """Read-only scan points of the range devices, for protocol servers."""

    @abstractmethod
    def device_names(self) -> tuple[str, ...]:
        """The device names in profile order."""

    @abstractmethod
    def current_points(self, device_name: str) -> RangePoints:
        """The newest scan of the device as map points.

        Raises KeyError for an unknown name. Raises RuntimeError when the device has no
        scan yet: an empty scan means that the device measured and saw nothing.
        """
