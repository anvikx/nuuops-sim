import math
from itertools import pairwise

import numpy as np
from numpy.typing import NDArray
from skimage.graph import route_through_array

from nuuops_sim.model import Pose
from nuuops_sim.service.no_path_error import NoPathError
from nuuops_sim.service.occupancy_grid import OccupancyGrid
from nuuops_sim.service.planned_path import PlannedPath

Cell = tuple[int, int]
MIN_CELLS_TO_SIMPLIFY = 3


class GlobalPlanner:
    """Cheapest 8-connected path on an OccupancyGrid. Does not import or use IR-SIM."""

    def __init__(self, grid: OccupancyGrid) -> None:
        self._grid = grid

    def plan(self, start: Pose, goal: Pose) -> PlannedPath:
        return self._plan(start, goal, self._grid.cost)

    def plan_around_hits(
        self, start: Pose, goal: Pose, hits_mm: NDArray[np.float64]
    ) -> PlannedPath:
        """Plan with laser hits as extra obstacles. The static grid is not rebuilt."""
        cost_with_hits = self._grid.cost_with_hits(hits_mm, start.x_mm, start.y_mm)
        return self._plan(start, goal, cost_with_hits)

    def _plan(self, start: Pose, goal: Pose, cost_grid: NDArray[np.float64]) -> PlannedPath:
        start_cell = self._grid.to_cell(start.x_mm, start.y_mm)
        route_start_cell = self._route_start_cell(start)
        cells = self._route(route_start_cell, self._goal_cell(goal), cost_grid)
        # Keep the move out of the inflation band as its own leg. Without the start cell, the
        # caller swaps the free cell for the start pose and cuts the corner by the obstacle.
        if route_start_cell != start_cell:
            cells = [start_cell, *cells]
        waypoints_mm = tuple(self._grid.to_world(*cell) for cell in _drop_collinear(cells))
        return PlannedPath(waypoints_mm=waypoints_mm, length_mm=_polyline_length_mm(waypoints_mm))

    def _route_start_cell(self, start: Pose) -> Cell:
        free_cell = self._grid.free_cell_near(start.x_mm, start.y_mm)
        if free_cell is None:
            raise NoPathError(_blocked_message("start", start))
        return free_cell

    def _goal_cell(self, goal: Pose) -> Cell:
        if self._grid.is_blocked(goal.x_mm, goal.y_mm):
            raise NoPathError(_blocked_message("goal", goal))
        return self._grid.to_cell(goal.x_mm, goal.y_mm)

    def _route(
        self, start_cell: Cell, goal_cell: Cell, cost_grid: NDArray[np.float64]
    ) -> list[Cell]:
        try:
            cells, cost = route_through_array(  # type: ignore[no-untyped-call]
                cost_grid, start_cell, goal_cell, fully_connected=True, geometric=True
            )
        except ValueError as error:
            msg = f"no free route from cell {start_cell} to cell {goal_cell}"
            raise NoPathError(msg) from error
        # A laser hit can block the free start cell, and the route then costs inf.
        if not math.isfinite(cost):
            msg = f"no free route from cell {start_cell} to cell {goal_cell}"
            raise NoPathError(msg)
        return [(int(row), int(column)) for row, column in cells]


def _blocked_message(label: str, pose: Pose) -> str:
    return f"{label} ({pose.x_mm:.0f}, {pose.y_mm:.0f}) mm is blocked or outside the map"


def _polyline_length_mm(waypoints_mm: tuple[tuple[float, float], ...]) -> float:
    return sum(math.dist(start_mm, end_mm) for start_mm, end_mm in pairwise(waypoints_mm))


def _drop_collinear(cells: list[Cell]) -> list[Cell]:
    if len(cells) < MIN_CELLS_TO_SIMPLIFY:
        return cells
    kept = [cells[0]]
    for previous, current, following in zip(cells, cells[1:], cells[2:], strict=False):
        if _step(previous, current) != _step(current, following):
            kept.append(current)
    kept.append(cells[-1])
    return kept


def _step(origin: Cell, target: Cell) -> Cell:
    return target[0] - origin[0], target[1] - origin[1]
