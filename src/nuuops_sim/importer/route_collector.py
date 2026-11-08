from nuuops_sim.importer.map_fields import NumberedLine, split_fields
from nuuops_sim.importer.map_format_error import MapFormatError
from nuuops_sim.model import Route

ROUTE_INFO_PREFIX = "RouteInfo: "
ROUTE_TYPE = "Route"
GOAL_TASK_TYPE = "GoalTask"
GOTO_TASK = "goto"
NAME_INDEX = 1
TASK_NAME_INDEX = 1
GOAL_NAME_INDEX = 2
GOAL_TASK_FIELD_COUNT = 3


class RouteCollector:
    """Builds routes from RouteInfo lines.

    A `Route "name"` line opens a route and each following `GoalTask "goto" "goal"` adds a
    stop. The `_goto` echo lines and the _everyBefore and _everyAfter hooks are not stops.
    """

    def routes(self, rows: list[NumberedLine]) -> tuple[Route, ...]:
        names: list[str] = []
        stops: list[list[str]] = []
        for line_number, text in rows:
            if not text.startswith(ROUTE_INFO_PREFIX):
                continue
            fields = split_fields(text.removeprefix(ROUTE_INFO_PREFIX), line_number)
            self._apply(fields, line_number, names, stops)
        return tuple(
            Route(name=name, goal_names=tuple(goal_names))
            for name, goal_names in zip(names, stops, strict=True)
        )

    def _apply(
        self, fields: list[str], line_number: int, names: list[str], stops: list[list[str]]
    ) -> None:
        if not fields:
            return
        if fields[0] == ROUTE_TYPE:
            self._open_route(fields, line_number, names, stops)
            return
        if fields[0] == GOAL_TASK_TYPE and names:
            self._add_stop(fields, line_number, stops)

    def _open_route(
        self, fields: list[str], line_number: int, names: list[str], stops: list[list[str]]
    ) -> None:
        if len(fields) <= NAME_INDEX:
            raise MapFormatError(line_number, "Route needs a name")
        names.append(fields[NAME_INDEX])
        stops.append([])

    def _add_stop(self, fields: list[str], line_number: int, stops: list[list[str]]) -> None:
        if len(fields) < GOAL_TASK_FIELD_COUNT:
            raise MapFormatError(line_number, "GoalTask needs a task and a goal name")
        if fields[TASK_NAME_INDEX] == GOTO_TASK:
            stops[-1].append(fields[GOAL_NAME_INDEX])
