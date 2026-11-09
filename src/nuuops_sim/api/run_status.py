from dataclasses import dataclass

from nuuops_sim.scenario.check_outcome import CheckOutcome


@dataclass(frozen=True, slots=True)
class RunStatus:
    scenario_name: str
    run_mode: str
    is_paused: bool
    tick_count: int
    virtual_time_us: int
    outcomes: tuple[CheckOutcome, ...]
