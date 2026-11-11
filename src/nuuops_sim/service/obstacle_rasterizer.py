import numpy as np
from numpy.typing import NDArray
from scipy import ndimage
from skimage.draw import line

from nuuops_sim.model import ForbiddenArea, WorldModel
from nuuops_sim.service.grid_frame import GridFrame


class ObstacleRasterizer:
    """Turns world geometry into boolean cell masks on one GridFrame."""

    def __init__(self, frame: GridFrame) -> None:
        self._frame = frame

    def occupied(self, world: WorldModel) -> NDArray[np.bool_]:
        """Cells under walls, map points and forbidden areas. Not inflated."""
        mask = self._empty_mask()
        self._mark_walls(mask, world.line_segments_mm)
        self._mark_points(mask, world.points_mm)
        for area in world.forbidden_areas:
            self._mark_area(mask, area)
        return mask

    def clearance_mm(self, occupied: NDArray[np.bool_]) -> NDArray[np.float64]:
        """Distance from each cell centre to the nearest occupied cell centre, inf when none."""
        # The transform of a mask with no occupied cell is not defined: scipy gives finite
        # garbage.
        if not occupied.any():
            return np.full(occupied.shape, np.inf)
        # Euclidean distance (not a square kernel) so diagonal walls get the same margin.
        distance_cells = np.asarray(ndimage.distance_transform_edt(~occupied), dtype=np.float64)
        return distance_cells * self._frame.cell_size_mm

    def points(
        self, points_mm: NDArray[np.float64], inflation_radius_mm: float
    ) -> NDArray[np.bool_]:
        """Inflated mask of loose points, such as laser hits. Points off the frame are dropped."""
        mask = self._empty_mask()
        for x_mm, y_mm in points_mm:
            row_index, column_index = self._frame.to_cell(x_mm, y_mm)
            # Dropped, not clipped: a negative index would wrap to the far edge of the array.
            if self._frame.contains_cell(row_index, column_index):
                mask[row_index, column_index] = True
        return np.asarray(self.clearance_mm(mask) <= inflation_radius_mm, dtype=np.bool_)

    def _empty_mask(self) -> NDArray[np.bool_]:
        return np.zeros((self._frame.row_count, self._frame.column_count), dtype=np.bool_)

    def _mark_walls(self, mask: NDArray[np.bool_], segments_mm: NDArray[np.float64]) -> None:
        # skimage line covers every cell the segment crosses in 8 connectivity, so no gaps.
        for start_x_mm, start_y_mm, end_x_mm, end_y_mm in segments_mm:
            start_row, start_column = self._frame.to_cell(start_x_mm, start_y_mm)
            end_row, end_column = self._frame.to_cell(end_x_mm, end_y_mm)
            rows, columns = line(start_row, start_column, end_row, end_column)  # type: ignore[no-untyped-call]
            mask[rows, columns] = True

    def _mark_points(self, mask: NDArray[np.bool_], points_mm: NDArray[np.float64]) -> None:
        for x_mm, y_mm in points_mm:
            row_index, column_index = self._frame.to_cell(x_mm, y_mm)
            mask[row_index, column_index] = True

    def _mark_area(self, mask: NDArray[np.bool_], area: ForbiddenArea) -> None:
        corners_x_mm = [corner[0] for corner in area.corners_mm]
        corners_y_mm = [corner[1] for corner in area.corners_mm]
        min_row, min_column = self._frame.to_cell(min(corners_x_mm), min(corners_y_mm))
        max_row, max_column = self._frame.to_cell(max(corners_x_mm), max(corners_y_mm))
        for row_index in range(max(min_row, 0), min(max_row, self._frame.row_count - 1) + 1):
            self._mark_area_row(mask, area, row_index, min_column, max_column)

    def _mark_area_row(
        self,
        mask: NDArray[np.bool_],
        area: ForbiddenArea,
        row_index: int,
        min_column: int,
        max_column: int,
    ) -> None:
        last_column = min(max_column, self._frame.column_count - 1)
        for column_index in range(max(min_column, 0), last_column + 1):
            x_mm, y_mm = self._frame.to_world(row_index, column_index)
            # OR, not assign: areas share one mask and their bounding boxes can overlap.
            mask[row_index, column_index] |= area.contains(x_mm, y_mm)
