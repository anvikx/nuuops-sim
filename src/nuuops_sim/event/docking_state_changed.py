from dataclasses import dataclass

from nuuops_sim.model.charge_state import ChargeState
from nuuops_sim.model.docking_state import DockingState
from nuuops_sim.model.forced_docking_state import ForcedDockingState


@dataclass(frozen=True, slots=True)
class DockingStateChanged:
    """Docking state moved to a new value. ARCL always reports all three facts together."""

    stamp_us: int
    docking_state: DockingState
    forced_state: ForcedDockingState
    charge_state: ChargeState
