from dataclasses import dataclass

from nuuops_sim.config import ScheduledFault


@dataclass(frozen=True)
class AppliedFault:
    applied_at_us: int
    fault: ScheduledFault
