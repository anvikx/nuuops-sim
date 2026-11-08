from dataclasses import dataclass

from nuuops_sim.model.patrol_mode import PatrolMode


@dataclass(frozen=True, slots=True)
class PatrolStarted:
    """Robot began a patrol route. One lap prints a different line (vault arcl_commands.md:243)."""

    stamp_us: int
    route_name: str
    patrol_mode: PatrolMode
