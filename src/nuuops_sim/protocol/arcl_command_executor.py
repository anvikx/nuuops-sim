from collections.abc import Iterable, Sequence
from typing import assert_never

from nuuops_sim.event.failed_going_to import FailedGoingTo
from nuuops_sim.model.patrol_mode import PatrolMode
from nuuops_sim.model.world_model import WorldModel
from nuuops_sim.port.navigation_port import NavigationPort
from nuuops_sim.port.range_device_port import RangeDevicePort
from nuuops_sim.port.telemetry_port import TelemetryPort
from nuuops_sim.protocol.arcl_command import ArclCommand
from nuuops_sim.protocol.arcl_line_formatter import ArclLineFormatter
from nuuops_sim.protocol.arcl_server import ArclServer
from nuuops_sim.protocol.do_task_command import DoTaskCommand
from nuuops_sim.protocol.dock_command import DockCommand
from nuuops_sim.protocol.empty_line_command import EmptyLineCommand
from nuuops_sim.protocol.get_faults_command import GetFaultsCommand
from nuuops_sim.protocol.get_goals_command import GetGoalsCommand
from nuuops_sim.protocol.get_routes_command import GetRoutesCommand
from nuuops_sim.protocol.goto_command import GotoCommand
from nuuops_sim.protocol.goto_point_command import GotoPointCommand
from nuuops_sim.protocol.malformed_command import MalformedCommand
from nuuops_sim.protocol.map_object_info_command import MapObjectInfoCommand
from nuuops_sim.protocol.one_line_status_command import OneLineStatusCommand
from nuuops_sim.protocol.patrol_command import PatrolCommand
from nuuops_sim.protocol.query_dock_status_command import QueryDockStatusCommand
from nuuops_sim.protocol.query_motors_command import QueryMotorsCommand
from nuuops_sim.protocol.range_device_command import RangeDeviceCommand
from nuuops_sim.protocol.status_command import StatusCommand
from nuuops_sim.protocol.stop_command import StopCommand
from nuuops_sim.protocol.task_error_command import TaskErrorCommand
from nuuops_sim.protocol.undock_command import UndockCommand
from nuuops_sim.protocol.unknown_command import UnknownCommand

type _MotionCommand = (
    GotoCommand
    | GotoPointCommand
    | PatrolCommand
    | StopCommand
    | DockCommand
    | UndockCommand
    | DoTaskCommand
)
type _QueryCommand = (
    StatusCommand
    | OneLineStatusCommand
    | GetGoalsCommand
    | GetRoutesCommand
    | QueryMotorsCommand
    | QueryDockStatusCommand
    | GetFaultsCommand
    | MapObjectInfoCommand
    | RangeDeviceCommand
)

# The line text does not carry the stamp, so a formatted failure needs none.
_NO_STAMP_US = 0


class ArclCommandExecutor:
    """Runs one parsed command at tick step 3 and queues its direct reply.

    goto, gotoPoint, patrol, dock, undock, stop and doTask get no echo. The real robot answers
    them only with pushed events (Going to, Stopping, Stopped, DockingState), which
    ArclEventRelay sends. The doTask "Will do task" line is a direct reply on the robot, the sim
    pushes it so it comes after the Interrupted line of a cut off activity.
    """

    def __init__(
        self,
        navigation: NavigationPort,
        telemetry: TelemetryPort,
        world: WorldModel,
        range_devices: RangeDevicePort,
        server: ArclServer,
        formatter: ArclLineFormatter,
    ) -> None:
        self._navigation = navigation
        self._telemetry = telemetry
        self._world = world
        self._range_devices = range_devices
        self._server = server
        self._formatter = formatter

    def execute(self, session_id: str, command: ArclCommand) -> None:
        match command:
            case (
                GotoCommand()
                | GotoPointCommand()
                | PatrolCommand()
                | StopCommand()
                | DockCommand()
                | UndockCommand()
                | DoTaskCommand()
            ):
                self._start_motion(session_id, command)
            case (
                StatusCommand()
                | OneLineStatusCommand()
                | MapObjectInfoCommand()
                | GetGoalsCommand()
                | GetRoutesCommand()
                | QueryMotorsCommand()
                | QueryDockStatusCommand()
                | GetFaultsCommand()
                | RangeDeviceCommand()
            ):
                self._answer_query(session_id, command)
            case UnknownCommand():
                self._reply(session_id, [self._formatter.unknown_command()])
            case MalformedCommand(reason=reason):
                self._reply(session_id, [self._formatter.command_error(reason)])
            case TaskErrorCommand(command_text=command_text, reason=reason):
                lines = [
                    self._formatter.task_command_error(command_text),
                    self._formatter.command_error(reason),
                ]
                self._reply(session_id, lines)
            case EmptyLineCommand():
                return
            case _:
                assert_never(command)

    def _start_motion(self, session_id: str, command: _MotionCommand) -> None:
        match command:
            case GotoCommand(goal_name=goal_name):
                self._go_to_goal(session_id, goal_name)
            case GotoPointCommand(target=target):
                self._navigation.go_to_point(target)
            case PatrolCommand(route_name=route_name, mode=mode):
                self._patrol(session_id, route_name, mode)
            case StopCommand():
                self._navigation.stop()
            case DockCommand():
                self._navigation.dock()
            case UndockCommand():
                self._navigation.undock()
            case DoTaskCommand(task=task):
                self._navigation.do_task(task)
            case _:
                assert_never(command)

    def _go_to_goal(self, session_id: str, goal_name: str) -> None:
        try:
            self._navigation.go_to_goal(goal_name)
        except KeyError:
            # vault arcl_commands.md:2041. The vault has no text for a goal the map lacks, so
            # the failed goal line is the closest documented answer.
            failure = FailedGoingTo(_NO_STAMP_US, goal_name, "unknown goal")
            self._reply(session_id, [self._formatter.format_event(failure)])

    def _patrol(self, session_id: str, route_name: str, mode: PatrolMode) -> None:
        try:
            self._navigation.patrol(route_name, mode)
        except KeyError:
            # The vault has no route error text. CommandErrorDescription is the only rejection
            # NuuOps recognises as a failed command (ArclResponse.java:33).
            reason = f"unknown route {route_name}"
            self._reply(session_id, [self._formatter.command_error(reason)])

    def _answer_query(self, session_id: str, command: _QueryCommand) -> None:
        lines: Sequence[str]
        match command:
            case StatusCommand():
                lines = self._formatter.format_status(self._telemetry.snapshot())
            case OneLineStatusCommand():
                lines = [self._formatter.format_one_line_status(self._telemetry.snapshot())]
            case MapObjectInfoCommand(object_name=object_name):
                lines = self._map_object_lines(object_name)
            case GetGoalsCommand():
                lines = self._formatter.goal_list(list(self._world.goals))
            case GetRoutesCommand():
                lines = self._formatter.route_list(list(self._world.routes))
            case QueryMotorsCommand():
                e_stop_state = self._telemetry.snapshot().e_stop_state
                lines = [self._formatter.motor_state(e_stop_state)]
            case QueryDockStatusCommand():
                lines = [self._formatter.dock_status(self._telemetry.snapshot())]
            case GetFaultsCommand():
                fault_names = self._telemetry.snapshot().active_fault_names
                lines = self._formatter.fault_list(fault_names)
            case RangeDeviceCommand(device_name=device_name):
                lines = [self._range_device_line(device_name)]
            case _:
                assert_never(command)
        self._reply(session_id, lines)

    def _map_object_lines(self, object_name: str) -> Sequence[str]:
        try:
            goal = self._world.goal(object_name)
        except KeyError:
            # The vault has no mapObjectInfo error text. CommandErrorDescription is the only
            # rejection NuuOps recognises as a failed command (ArclResponse.java:33).
            return [self._formatter.command_error(f"unknown map object {object_name}")]
        return self._formatter.goal_info(goal)

    def _range_device_line(self, device_name: str) -> str:
        try:
            points = self._range_devices.current_points(device_name)
        except KeyError:
            # Assumed: no robot reply to an unknown device name is logged. CommandErrorDescription
            # is the only rejection NuuOps recognises as a failed command (ArclResponse.java:33).
            return self._formatter.command_error(f"unknown range device {device_name}")
        return self._formatter.range_device_points(points)

    def _reply(self, session_id: str, lines: Iterable[str]) -> None:
        for line in lines:
            self._server.send_to(session_id, line)
