from dataclasses import dataclass

from nuuops_sim.model.e_stop_state import EStopState


@dataclass(frozen=True, slots=True)
class EStopChanged:
    """Emergency stop was pressed or released."""

    stamp_us: int
    e_stop_state: EStopState
