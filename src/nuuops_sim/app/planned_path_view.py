from nuuops_sim.engine import IRSimEngine
from nuuops_sim.service import NavigationController


class PlannedPathView:
    """Hands the current goto path to the sim window each tick.

    Lives in app because the engine may not import navigation.
    """

    def __init__(self, navigation: NavigationController, engine: IRSimEngine) -> None:
        self._navigation = navigation
        self._engine = engine

    def step(self, _dt_s: float) -> None:
        self._engine.show_planned_path(self._navigation.planned_waypoints_mm)
