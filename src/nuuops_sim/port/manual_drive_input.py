from abc import ABC, abstractmethod

from nuuops_sim.model import ManualDriveRequest


class ManualDriveInput(ABC):
    """Drive keys held in the sim window. The engine reads them, the navigation layer acts."""

    @abstractmethod
    def request(self) -> ManualDriveRequest: ...
