import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model import WorldModel
from nuuops_sim.service.grid_frame import GridFrame
from nuuops_sim.service.obstacle_rasterizer import ObstacleRasterizer

DEFAULT_CELL_SIZE_MM = 100.0
FREE_COST = 1.0
BLOCKED_COST = np.inf


class OccupancyGrid:
    """Planning grid: walls and points inflated by a radius, forbidden areas blocked.

    Forbidden areas live here only. Lasers do not see them.

    inflation_radius_mm: navigation should pass the circumscribed radius of the footprint.
    The robot turns on the spot and a waypoint carries no heading, so any heading must fit.
    Half the width would let the long axis clip a wall. (Open question for the navigation
    owner: the LD-90 corridors may be too tight for the circumscribed radius.)
    """

    def __init__(
        self,
        world: WorldModel,
        inflation_radius_mm: float,
        cell_size_mm: float = DEFAULT_CELL_SIZE_MM,
    ) -> None:
        if inflation_radius_mm < 0:
            msg = f"inflation_radius_mm must not be negative, got {inflation_radius_mm}"
            raise ValueError(msg)
        self._inflation_radius_mm = inflation_radius_mm
        self._frame = GridFrame.around(world, cell_size_mm)
        rasterizer = ObstacleRasterizer(self._frame)
        blocked_cells = rasterizer.obstacles(world, inflation_radius_mm) | rasterizer.forbidden(
            world.forbidden_areas
        )
        self._blocked_cells = blocked_cells
        self._cost = np.where(blocked_cells, BLOCKED_COST, FREE_COST)
        self._cost.flags.writeable = False

    @property
    def cost(self) -> NDArray[np.float64]:
        """Read-only. Free cells cost 1.0, blocked cells are inf (impassable for the planner)."""
        return self._cost

    def cost_with_hits(
        self,
        hits_mm: NDArray[np.float64],
        keep_free_x_mm: float,
        keep_free_y_mm: float,
    ) -> NDArray[np.float64]:
        """Cost array with laser hits added as obstacles. The static cells stay cached.

        Cells within the inflation radius of the keep free point are not blocked by hits: the
        robot stands there, so its own start cell must stay free or no plan could begin.
        """
        extra_blocked = ObstacleRasterizer(self._frame).points(hits_mm, self._inflation_radius_mm)
        extra_blocked &= ~self._disk(keep_free_x_mm, keep_free_y_mm)
        return np.where(self._blocked_cells | extra_blocked, BLOCKED_COST, FREE_COST)

    @property
    def cell_size_mm(self) -> float:
        return self._frame.cell_size_mm

    @property
    def shape(self) -> tuple[int, int]:
        return self._frame.row_count, self._frame.column_count

    def to_cell(self, x_mm: float, y_mm: float) -> tuple[int, int]:
        """May return an index outside the grid. Check with is_cell_blocked or is_blocked."""
        return self._frame.to_cell(x_mm, y_mm)

    def to_world(self, row_index: int, column_index: int) -> tuple[float, float]:
        return self._frame.to_world(row_index, column_index)

    def is_cell_blocked(self, row_index: int, column_index: int) -> bool:
        # Fail closed: a cell outside the grid is unknown, so it is blocked.
        if not self._frame.contains_cell(row_index, column_index):
            return True
        return bool(self._blocked_cells[row_index, column_index])

    def _disk(self, centre_x_mm: float, centre_y_mm: float) -> NDArray[np.bool_]:
        rows, columns = np.ogrid[: self._frame.row_count, : self._frame.column_count]
        centre_row, centre_column = self._frame.to_cell(centre_x_mm, centre_y_mm)
        distance_mm_squared = (
            (rows - centre_row) ** 2 + (columns - centre_column) ** 2
        ) * self._frame.cell_size_mm**2
        return np.asarray(distance_mm_squared <= self._inflation_radius_mm**2, dtype=np.bool_)

    def is_blocked(self, x_mm: float, y_mm: float) -> bool:
        return self.is_cell_blocked(*self._frame.to_cell(x_mm, y_mm))
