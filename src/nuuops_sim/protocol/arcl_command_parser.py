import math
from collections.abc import Callable

from nuuops_sim.model.patrol_mode import PatrolMode
from nuuops_sim.model.pose import Pose
from nuuops_sim.protocol import command_words
from nuuops_sim.protocol.arcl_command import ArclCommand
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
from nuuops_sim.protocol.status_command import StatusCommand
from nuuops_sim.protocol.stop_command import StopCommand
from nuuops_sim.protocol.undock_command import UndockCommand
from nuuops_sim.protocol.unknown_command import UnknownCommand

QUOTE = '"'
GOTO_POINT_VALUE_COUNT = 3

type _CommandBuilder = Callable[[str, str], ArclCommand]


class ArclCommandParser:
    """Turns one ARCL text line into a typed command. Never raises."""

    def __init__(self) -> None:
        self._builders: dict[str, _CommandBuilder] = {
            command_words.GOTO: self._goto,
            command_words.GOTO_POINT: self._goto_point,
            command_words.PATROL: self._patrol_repeated,
            command_words.PATROL_ONCE: self._patrol_once,
            command_words.STOP: self._no_argument(StopCommand),
            command_words.DOCK: self._no_argument(DockCommand),
            command_words.UNDOCK: self._no_argument(UndockCommand),
            command_words.STATUS: self._no_argument(StatusCommand),
            command_words.GET_GOALS: self._no_argument(GetGoalsCommand),
            command_words.GET_ROUTES: self._no_argument(GetRoutesCommand),
            command_words.QUERY_MOTORS: self._no_argument(QueryMotorsCommand),
            command_words.QUERY_DOCK_STATUS: self._no_argument(QueryDockStatusCommand),
            command_words.GET_FAULTS: self._no_argument(GetFaultsCommand),
            command_words.ONE_LINE_STATUS: self._no_argument(OneLineStatusCommand),
            command_words.MAP_OBJECT_INFO: self._map_object_info,
        }

    def parse(self, line: str) -> ArclCommand:
        command_text = line.strip()
        if not command_text:
            return EmptyLineCommand(command_text)

        command_word, _, argument_text = command_text.partition(" ")
        builder = self._builders.get(command_word.lower())
        if builder is None:
            return UnknownCommand(command_text)

        return builder(command_text, argument_text.strip())

    def _no_argument(self, command_type: Callable[[str], ArclCommand]) -> _CommandBuilder:
        def build(command_text: str, argument_text: str) -> ArclCommand:
            if argument_text:
                return MalformedCommand(command_text, "takes no arguments")
            return command_type(command_text)

        return build

    def _goto(self, command_text: str, argument_text: str) -> ArclCommand:
        # ARCL takes the whole rest of the line as the goal name, unquoted: "goto Infront Of Dock".
        if not argument_text:
            return MalformedCommand(command_text, "goal name missing")
        return GotoCommand(command_text, argument_text)

    def _goto_point(self, command_text: str, argument_text: str) -> ArclCommand:
        values = argument_text.split()
        if len(values) != GOTO_POINT_VALUE_COUNT:
            return MalformedCommand(command_text, "expected x_mm y_mm heading_deg")
        try:
            x_mm, y_mm, heading_deg = (float(value) for value in values)
        except ValueError:
            return MalformedCommand(command_text, "x_mm y_mm heading_deg must be numbers")
        if not all(math.isfinite(value) for value in (x_mm, y_mm, heading_deg)):
            # float() accepts "nan" and "inf"; a non finite target would poison the planner.
            return MalformedCommand(command_text, "x_mm y_mm heading_deg must be finite")
        return GotoPointCommand(command_text, Pose(x_mm, y_mm, heading_deg))

    def _map_object_info(self, command_text: str, argument_text: str) -> ArclCommand:
        # NuuOps wraps a name that has spaces in double quotes (ArclCommand.java:116-117).
        object_name = argument_text.removeprefix(QUOTE).removesuffix(QUOTE)
        if not object_name:
            return MalformedCommand(command_text, "object name missing")
        return MapObjectInfoCommand(command_text, object_name)

    def _patrol_once(self, command_text: str, argument_text: str) -> ArclCommand:
        return self._patrol(command_text, argument_text, PatrolMode.ONCE)

    def _patrol_repeated(self, command_text: str, argument_text: str) -> ArclCommand:
        return self._patrol(command_text, argument_text, PatrolMode.REPEATED)

    def _patrol(self, command_text: str, argument_text: str, mode: PatrolMode) -> ArclCommand:
        # NuuOps wraps a route name that has spaces in double quotes (ArclCommand.java:116-117).
        route_name = argument_text.removeprefix(QUOTE).removesuffix(QUOTE)
        if not route_name:
            return MalformedCommand(command_text, "route name missing")
        return PatrolCommand(command_text, route_name, mode)
