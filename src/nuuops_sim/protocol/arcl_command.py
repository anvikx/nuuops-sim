"""Closed union of parsed ARCL lines, so a session can match it exhaustively."""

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

type ArclCommand = (
    GotoCommand
    | GotoPointCommand
    | PatrolCommand
    | StopCommand
    | DockCommand
    | UndockCommand
    | DoTaskCommand
    | StatusCommand
    | GetGoalsCommand
    | GetRoutesCommand
    | QueryMotorsCommand
    | QueryDockStatusCommand
    | GetFaultsCommand
    | OneLineStatusCommand
    | MapObjectInfoCommand
    | RangeDeviceCommand
    | UnknownCommand
    | MalformedCommand
    | TaskErrorCommand
    | EmptyLineCommand
)
