from dataclasses import dataclass

from nuuops_sim.port.person_move_input import PersonMoveInput
from nuuops_sim.port.sim_engine_port import SimEnginePort
from nuuops_sim.protocol.arcl_command_executor import ArclCommandExecutor
from nuuops_sim.protocol.arcl_server import ArclServer
from nuuops_sim.runtime.after_sensor_stepper import AfterSensorStepper
from nuuops_sim.runtime.command_inbox import CommandInbox
from nuuops_sim.runtime.frame_drawer import FrameDrawer
from nuuops_sim.service.manual_driver import ManualDriver
from nuuops_sim.service.navigation_controller import NavigationController
from nuuops_sim.service.obstacle_set import ObstacleSet
from nuuops_sim.service.robot_body import RobotBody
from nuuops_sim.service.robot_sensors import RobotSensors


@dataclass(frozen=True, slots=True)
class TickParticipants:
    """Everything stepped each tick, so SimRuntime keeps a short constructor."""

    inbox: CommandInbox
    executor: ArclCommandExecutor
    obstacles: ObstacleSet
    navigation: NavigationController
    body: RobotBody
    engine: SimEnginePort
    sensors: RobotSensors
    server: ArclServer
    after_sensors: tuple[AfterSensorStepper, ...] = ()
    # Both only with the sim window: held keys drive, and the frames show the run.
    manual_driver: ManualDriver | None = None
    frame_drawer: FrameDrawer | None = None
    # Only when the arrow keys walk a person. The runtime drops the held keys at a pause.
    person_move_input: PersonMoveInput | None = None
