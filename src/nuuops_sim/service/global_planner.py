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
    """Shortest 8-connected path on an OccupancyGrid. Does not import or use IR-SIM."""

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
        start_cell = self._free_cell("start", start)
        goal_cell = self._free_cell("goal", goal)
        cells, cost = self._route(start_cell, goal_cell, cost_grid)
        waypoints_mm = tuple(self._grid.to_world(*cell) for cell in _drop_collinear(cells))
        return PlannedPath(waypoints_mm=waypoints_mm, length_mm=cost * self._grid.cell_size_mm)

    def _free_cell(self, label: str, pose: Pose) -> Cell:
        if self._grid.is_blocked(pose.x_mm, pose.y_mm):
            msg = f"{label} ({pose.x_mm:.0f}, {pose.y_mm:.0f}) mm is blocked or outside the map"
            raise NoPathError(msg)
        return self._grid.to_cell(pose.x_mm, pose.y_mm)

    def _route(
        self, start_cell: Cell, goal_cell: Cell, cost_grid: NDArray[np.float64]
    ) -> tuple[list[Cell], float]:
        try:
            cells, cost = route_through_array(  # type: ignore[no-untyped-call]
                cost_grid, start_cell, goal_cell, fully_connected=True, geometric=True
            )
        except ValueError as error:
            msg = f"no free route from cell {start_cell} to cell {goal_cell}"
            raise NoPathError(msg) from error
        return [(int(row), int(column)) for row, column in cells], float(cost)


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
