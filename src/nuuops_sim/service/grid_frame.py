import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model import WorldModel

# Free cells around the outermost obstacle, so an inflated wall never touches the array edge.
BORDER_CELLS = 1


@dataclass(frozen=True, slots=True)
class GridFrame:
    """Maps world millimetres to cell indexes. Row follows y, column follows x."""

    origin_x_mm: float
    origin_y_mm: float
    cell_size_mm: float
    row_count: int
    column_count: int

    @classmethod
    def around(cls, world: WorldModel, cell_size_mm: float) -> "GridFrame":
        if cell_size_mm <= 0:
            msg = f"cell_size_mm must be positive, got {cell_size_mm}"
            raise ValueError(msg)
        corners_mm = _all_corners_mm(world)
        min_x_mm, min_y_mm = corners_mm.min(axis=0)
        max_x_mm, max_y_mm = corners_mm.max(axis=0)
        return cls(
            origin_x_mm=float(min_x_mm) - BORDER_CELLS * cell_size_mm,
            origin_y_mm=float(min_y_mm) - BORDER_CELLS * cell_size_mm,
            cell_size_mm=cell_size_mm,
            row_count=math.ceil((max_y_mm - min_y_mm) / cell_size_mm) + 1 + 2 * BORDER_CELLS,
            column_count=math.ceil((max_x_mm - min_x_mm) / cell_size_mm) + 1 + 2 * BORDER_CELLS,
        )

    def contains_cell(self, row_index: int, column_index: int) -> bool:
        return 0 <= row_index < self.row_count and 0 <= column_index < self.column_count

    def to_cell(self, x_mm: float, y_mm: float) -> tuple[int, int]:
        row_index = math.floor((y_mm - self.origin_y_mm) / self.cell_size_mm)
        column_index = math.floor((x_mm - self.origin_x_mm) / self.cell_size_mm)
        return row_index, column_index

    def to_world(self, row_index: int, column_index: int) -> tuple[float, float]:
        return (
            self.origin_x_mm + (column_index + 0.5) * self.cell_size_mm,
            self.origin_y_mm + (row_index + 0.5) * self.cell_size_mm,
        )


def _all_corners_mm(world: WorldModel) -> NDArray[np.float64]:
    # A forbidden area can extend past the header min/max box, so bounds come from the data.
    # The header box is also included: a map without walls or points has no other data.
    parts = [
        np.array([world.min_corner_mm, world.max_corner_mm], dtype=np.float64),
        world.line_segments_mm[:, 0:2],
        world.line_segments_mm[:, 2:4],
        world.points_mm,
        *(np.array(area.corners_mm, dtype=np.float64) for area in world.forbidden_areas),
    ]
    return np.vstack(parts)
