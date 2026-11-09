from dataclasses import dataclass

from nuuops_sim.model.charge_state import ChargeState
from nuuops_sim.model.docking_state import DockingState
from nuuops_sim.model.e_stop_state import EStopState
from nuuops_sim.model.environment_reading import EnvironmentReading
from nuuops_sim.model.forced_docking_state import ForcedDockingState
from nuuops_sim.model.pose import Pose
from nuuops_sim.model.robot_activity import RobotActivity
from nuuops_sim.model.twist import Twist

MAX_STATE_OF_CHARGE_PERCENT = 100.0


@dataclass(frozen=True, slots=True)
class RobotTelemetry:
    """Everything the ARCL status reply and NuuOps telemetry read.

    temperature_deg_c is None when the robot has no sensor reading (ARCL sends -127).
    activity_target_name is the goal or route named in the status text, None when idle.
    environment is the air and sound reading of this tick, which SensorEntityWriter sends.
    is_environment_write_stopped is True while a fault holds those writes back.
    """

    pose: Pose
    velocity: Twist
    localization_score: float
    state_of_charge_percent: float
    temperature_deg_c: float | None
    docking_state: DockingState
    forced_docking_state: ForcedDockingState
    charge_state: ChargeState
    e_stop_state: EStopState
    activity: RobotActivity
    activity_target_name: str | None
    active_fault_names: tuple[str, ...]
    environment: EnvironmentReading
    is_environment_write_stopped: bool

    def __post_init__(self) -> None:
        if not 0.0 <= self.localization_score <= 1.0:
            msg = f"localization_score must be in [0, 1], got {self.localization_score}"
            raise ValueError(msg)
        if not 0.0 <= self.state_of_charge_percent <= MAX_STATE_OF_CHARGE_PERCENT:
            msg = f"state_of_charge_percent must be in [0, 100], got {self.state_of_charge_percent}"
            raise ValueError(msg)
