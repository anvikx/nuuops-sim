from abc import ABC, abstractmethod


class SensorFaultTarget(ABC):
    """Faults on sensing. Only the scenario layer calls it."""

    @abstractmethod
    def force_localization_score(self, score: float, hold_s: float) -> None:
        """Report score instead of the computed one for hold_s of virtual time."""

    @abstractmethod
    def blind_laser(self, laser_name: str, hold_s: float) -> None:
        """Make every beam of the named laser read max range for hold_s; KeyError if unknown."""

    @abstractmethod
    def freeze_laser(self, laser_name: str, hold_s: float) -> None:
        """Make the named laser keep its last scan for hold_s; KeyError if unknown."""
