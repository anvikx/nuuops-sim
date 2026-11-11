import math

import numpy as np
from numpy.typing import NDArray
from scipy import ndimage
from skimage.draw import line

from nuuops_sim.model import WorldModel
from nuuops_sim.service.grid_frame import GridFrame
from nuuops_sim.service.obstacle_rasterizer import ObstacleRasterizer

DEFAULT_CELL_SIZE_MM = 100.0
FREE_COST = 1.0
BLOCKED_COST = np.inf
# Assumed: the ARAM cost function is not published. With 1.0, a cell at the inflation
# radius costs two free cells, and the cost falls in a straight line to one free cell at
# the preferred clearance.
CLEARANCE_COST_WEIGHT = 1.0


class OccupancyGrid:
    """Planning grid: walls, points and forbidden areas, each inflated by a radius.

    Forbidden areas live here only. Lasers do not see them.

    inflation_radius_mm: navigation should pass the circumscribed radius of the footprint.
    The robot turns on the spot and a waypoint carries no heading, so any heading must fit.
    Half the width would let the long axis clip a wall. (Open question for the navigation
    owner: the LD-90 corridors may be too tight for the circumscribed radius.)

    preferred_clearance_mm: free cells closer than this to an obstacle cost more, so a path
    keeps away from obstacles where there is room. A path on the edge of the inflation band
    puts the robot centre in a blocked cell after a small follow error. Zero turns it off.
    """

    def __init__(
        self,
        world: WorldModel,
        inflation_radius_mm: float,
        cell_size_mm: float = DEFAULT_CELL_SIZE_MM,
        preferred_clearance_mm: float = 0.0,
    ) -> None:
        if inflation_radius_mm < 0:
            msg = f"inflation_radius_mm must not be negative, got {inflation_radius_mm}"
            raise ValueError(msg)
        self._inflation_radius_mm = inflation_radius_mm
        self._frame = GridFrame.around(world, cell_size_mm)
        rasterizer = ObstacleRasterizer(self._frame)
        self._occupied_cells = rasterizer.occupied(world)
        clearance_mm = rasterizer.clearance_mm(self._occupied_cells)
        self._blocked_cells = np.asarray(clearance_mm <= inflation_radius_mm, dtype=np.bool_)
        self._cost = np.where(
            self._blocked_cells, BLOCKED_COST, self._free_cost(clearance_mm, preferred_clearance_mm)
        )
        self._cost.flags.writeable = False
        # For each blocked cell, the index of the nearest free cell. A free cell holds its own.
        self._nearest_free_indices = np.asarray(
            ndimage.distance_transform_edt(
                self._blocked_cells, return_distances=False, return_indices=True
            )
        )

    @property
    def cost(self) -> NDArray[np.float64]:
        """Read-only. Free cells cost 1.0 or more, blocked cells are inf (impassable)."""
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
        return np.where(extra_blocked, BLOCKED_COST, self._cost)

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

    def is_blocked(self, x_mm: float, y_mm: float) -> bool:
        return self.is_cell_blocked(*self._frame.to_cell(x_mm, y_mm))

    def free_cell_near(self, x_mm: float, y_mm: float) -> tuple[int, int] | None:
        """The cell of the point when free, else the nearest free cell in reach, else None.

        In reach: at most the inflation radius plus one cell diagonal away, and no wall,
        point or forbidden cell on the straight line to it. Pure pursuit lets the robot
        centre drift into the inflation band, and a plan must still start from there. A
        point on an obstacle, or in a gap too narrow for the robot, gets None.
        """
        cell = self._frame.to_cell(x_mm, y_mm)
        if not self._frame.contains_cell(*cell) or self._occupied_cells[cell]:
            return None
        if not self._blocked_cells[cell]:
            return cell

        free_cell = (
            int(self._nearest_free_indices[0][cell]),
            int(self._nearest_free_indices[1][cell]),
        )
        # A grid with no free cell gives an index of -1.
        if self.is_cell_blocked(*free_cell):
            return None
        if not self._is_in_reach(cell, free_cell):
            return None
        return free_cell

    def _is_in_reach(self, cell: tuple[int, int], free_cell: tuple[int, int]) -> bool:
        reach_mm = self._inflation_radius_mm + math.sqrt(2) * self._frame.cell_size_mm
        if math.dist(cell, free_cell) * self._frame.cell_size_mm > reach_mm:
            return False
        rows, columns = line(*cell, *free_cell)  # type: ignore[no-untyped-call]
        return not self._occupied_cells[rows, columns].any()

    def _free_cost(
        self, clearance_mm: NDArray[np.float64], preferred_clearance_mm: float
    ) -> NDArray[np.float64]:
        band_mm = preferred_clearance_mm - self._inflation_radius_mm
        if band_mm <= 0:
            return np.full(clearance_mm.shape, FREE_COST)
        # 1 at the inflation radius, 0 at the preferred clearance and beyond.
        shortfall = np.clip((preferred_clearance_mm - clearance_mm) / band_mm, 0.0, 1.0)
        return FREE_COST + CLEARANCE_COST_WEIGHT * shortfall

    def _disk(self, centre_x_mm: float, centre_y_mm: float) -> NDArray[np.bool_]:
        rows, columns = np.ogrid[: self._frame.row_count, : self._frame.column_count]
        centre_row, centre_column = self._frame.to_cell(centre_x_mm, centre_y_mm)
        distance_mm_squared = (
            (rows - centre_row) ** 2 + (columns - centre_column) ** 2
        ) * self._frame.cell_size_mm**2
        return np.asarray(distance_mm_squared <= self._inflation_radius_mm**2, dtype=np.bool_)
