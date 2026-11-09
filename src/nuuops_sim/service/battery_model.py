FULL_PERCENT = 100.0
# All rates assumed: battery_capacity_wh is unknown in the map and the repo, so rates are
# in percent, not Wh. Real robot showed 94.7 percent at the dock.
ASSUMED_INITIAL_PERCENT = 94.7
ASSUMED_DRAIN_PERCENT_PER_M = 0.01
ASSUMED_IDLE_DRAIN_PERCENT_PER_S = 0.0028
ASSUMED_CHARGE_PERCENT_PER_S = 0.011
MM_PER_M = 1000.0


class BatteryModel:
    """State of charge in percent. Drains with distance and time, charges while docked."""

    def __init__(
        self,
        low_charge_warning_percent: float,
        initial_percent: float = ASSUMED_INITIAL_PERCENT,
        drain_percent_per_m: float = ASSUMED_DRAIN_PERCENT_PER_M,
        idle_drain_percent_per_s: float = ASSUMED_IDLE_DRAIN_PERCENT_PER_S,
        charge_percent_per_s: float = ASSUMED_CHARGE_PERCENT_PER_S,
    ) -> None:
        self._low_charge_warning_percent = low_charge_warning_percent
        self._percent = self._clamped(initial_percent)
        self._drain_percent_per_m = drain_percent_per_m
        self._idle_drain_percent_per_s = idle_drain_percent_per_s
        self._charge_percent_per_s = charge_percent_per_s
        # Set by the DockingController.
        self.is_docked = False

    @property
    def state_of_charge_percent(self) -> float:
        return self._percent

    @property
    def is_full(self) -> bool:
        return self._percent >= FULL_PERCENT

    @property
    def is_low(self) -> bool:
        return self._percent < self._low_charge_warning_percent

    def step(self, dt_s: float, distance_travelled_mm: float) -> None:
        if self.is_docked:
            self._percent = self._clamped(self._percent + self._charge_percent_per_s * dt_s)
            return
        drain_percent = (
            self._drain_percent_per_m * distance_travelled_mm / MM_PER_M
            + self._idle_drain_percent_per_s * dt_s
        )
        self._percent = self._clamped(self._percent - drain_percent)

    @staticmethod
    def _clamped(percent: float) -> float:
        return min(FULL_PERCENT, max(0.0, percent))
