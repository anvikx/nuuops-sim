from abc import ABC, abstractmethod

from nuuops_sim.model import ManualPlacementOutcome, PersonPlan, WalkingSpeedChange


class ManualPersonTarget(ABC):
    """Where the key-walked person is placed and gets its speed. At most one exists at a time."""

    @abstractmethod
    def place_manual_person(self, plan: PersonPlan) -> ManualPlacementOutcome:
        """Places the person at the plan start. A goal or a group in the plan is not used.

        Raises DuplicateObstacleError if the plan id, or a leg id made from it, is in use.
        """

    @abstractmethod
    def walking_speed_mm_s(self) -> float:
        """The speed of the walked person, also while no person is placed."""

    @abstractmethod
    def change_walking_speed(self, change: WalkingSpeedChange) -> None:
        """Changes the speed by one step. At its limit the speed stays as it is."""
