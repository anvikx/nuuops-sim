"""patrol and patrolOnce. NuuOps quotes a route name with spaces (ArclCommand.java:113-122)."""

from dataclasses import dataclass

from nuuops_sim.model.patrol_mode import PatrolMode


@dataclass(frozen=True, slots=True)
class PatrolCommand:
    command_text: str
    route_name: str
    mode: PatrolMode
