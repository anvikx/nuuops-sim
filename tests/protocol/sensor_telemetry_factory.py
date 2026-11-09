"""Telemetry snapshots for the sensor writer tests."""

from nuuops_sim.model.charge_state import ChargeState
from nuuops_sim.model.docking_state import DockingState
from nuuops_sim.model.e_stop_state import EStopState
from nuuops_sim.model.environment_reading import EnvironmentReading
from nuuops_sim.model.forced_docking_state import ForcedDockingState
from nuuops_sim.model.pose import Pose
from nuuops_sim.model.robot_activity import RobotActivity
from nuuops_sim.model.robot_telemetry import RobotTelemetry
from nuuops_sim.model.twist import Twist


def telemetry_with(
    environment: EnvironmentReading,
    *,
    is_write_stopped: bool = False,
) -> RobotTelemetry:
    return RobotTelemetry(
        pose=Pose(x_mm=0.0, y_mm=0.0, heading_deg=0.0),
        velocity=Twist(0.0, 0.0),
        localization_score=1.0,
        state_of_charge_percent=80.0,
        temperature_deg_c=None,
        docking_state=DockingState.UNDOCKED,
        forced_docking_state=ForcedDockingState.UNFORCED,
        charge_state=ChargeState.NOT_CHARGING,
        e_stop_state=EStopState.RELEASED,
        activity=RobotActivity.IDLE,
        activity_target_name=None,
        active_fault_names=(),
        environment=environment,
        is_environment_write_stopped=is_write_stopped,
    )
