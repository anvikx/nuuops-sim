from dataclasses import dataclass

from nuuops_sim.model.engine_capability_error import EngineCapabilityError
from nuuops_sim.model.robot_body_spec import RobotBodySpec


@dataclass(frozen=True, slots=True)
class EngineCapabilities:
    engine_name: str
    max_laser_count: int
    supports_moving_obstacles: bool

    def check_supports(self, body: RobotBodySpec) -> None:
        """Fails at load, so a profile never meets an engine that would drop a laser."""
        if len(body.lasers) <= self.max_laser_count:
            return
        msg = (
            f"engine {self.engine_name} supports {self.max_laser_count} lasers, "
            f"profile needs {len(body.lasers)}"
        )
        raise EngineCapabilityError(msg)
