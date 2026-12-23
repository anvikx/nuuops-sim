from abc import ABC, abstractmethod

from nuuops_sim.model import ManualPlacementOutcome, PersonPlan


class ManualPersonTarget(ABC):
    """Where the key-walked person is placed. At most one exists at a time."""

    @abstractmethod
    def place_manual_person(self, plan: PersonPlan) -> ManualPlacementOutcome:
        """Places the person at the plan start. A goal or a group in the plan is not used.

        Raises DuplicateObstacleError if the plan id, or a leg id made from it, is in use.
        """
