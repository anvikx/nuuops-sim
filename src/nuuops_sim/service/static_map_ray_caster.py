import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model import MAP_POINT_CELL_MM, WorldModel
from nuuops_sim.port import MapRayCastPort

# Same axis aligned cell the engine draws per point, so expected and measured scans agree.
POINT_HALF_WIDTH_MM = MAP_POINT_CELL_MM / 2
FULL_TURN_DEG = 360.0
PARALLEL_EPSILON = 1e-9
# Half diagonal of a point cell: no beam outside this radius can touch the cell.
POINT_REACH_MM = POINT_HALF_WIDTH_MM * np.sqrt(2.0)
# One extra beam each side, because the nearest beam index is rounded.
ROUNDING_MARGIN_STEPS = 1
X_AXIS = 0
Y_AXIS = 1


def _cross(first: NDArray[np.float64], second: NDArray[np.float64]) -> NDArray[np.float64]:
    return first[..., 0] * second[..., 1] - first[..., 1] * second[..., 0]


def _thin_runs(points_mm: NDArray[np.float64], along_axis: int) -> NDArray[np.float64]:
    """Keep one point per cell width in each straight run of points, plus the run ends.

    A run is a row (or column) of points with gaps up to the map grid step. Kept points are at
    most one cell width apart, so their cells cover the same strip as the full run, and every
    range stays the same.
    Example: 20 mm grid, run at x = 0, 20, ..., 260 keeps x = 0, 100, 200, 260.
    """
    across_axis = 1 - along_axis
    order = np.lexsort((points_mm[:, along_axis], points_mm[:, across_axis]))
    sorted_mm: NDArray[np.float64] = points_mm[order]
    along_mm = sorted_mm[:, along_axis]
    across_mm = sorted_mm[:, across_axis]
    gaps_mm = np.diff(along_mm)
    is_same_line = np.diff(across_mm) == 0.0
    grid_step_mm = float(gaps_mm[is_same_line & (gaps_mm > 0.0)].min(initial=np.inf))
    points_per_cell = int(MAP_POINT_CELL_MM // grid_step_mm) if np.isfinite(grid_step_mm) else 0
    if points_per_cell <= 1:
        return points_mm

    is_run_start = np.concatenate(([True], ~is_same_line | (gaps_mm > grid_step_mm)))
    run_start_index = np.maximum.accumulate(np.where(is_run_start, np.arange(len(sorted_mm)), 0))
    position_in_run = np.arange(len(sorted_mm)) - run_start_index
    is_run_end = np.concatenate((is_run_start[1:], [True]))
    is_kept: NDArray[np.bool_] = (position_in_run % points_per_cell == 0) | is_run_end
    return sorted_mm[is_kept]


class StaticMapRayCaster(MapRayCastPort):
    """Ranges on the static map only: walls and points, never people.

    Segments are tested against every beam. Each point is tested only against the beams its cell
    can cover from the origin: a few for a far point, more for a near one. Beams must be evenly
    spaced.
    """

    def __init__(self, world: WorldModel) -> None:
        self._segments_mm = world.line_segments_mm
        self._points_mm = _thin_runs(_thin_runs(world.points_mm, X_AXIS), Y_AXIS)

    def cast(
        self,
        origin_x_mm: float,
        origin_y_mm: float,
        beam_angles_deg: NDArray[np.float64],
        max_range_mm: float,
    ) -> NDArray[np.float64]:
        """Range in mm per beam, max_range_mm where nothing is hit."""
        origin = np.array([origin_x_mm, origin_y_mm])
        ranges_mm = np.full(beam_angles_deg.shape, max_range_mm)
        angles_rad = np.deg2rad(beam_angles_deg)
        directions = np.stack([np.cos(angles_rad), np.sin(angles_rad)], axis=1)
        self._cast_segments(origin, directions, max_range_mm, ranges_mm)
        self._cast_points(origin, beam_angles_deg, directions, max_range_mm, ranges_mm)
        return ranges_mm

    def _cast_segments(
        self,
        origin: NDArray[np.float64],
        directions: NDArray[np.float64],
        max_range_mm: float,
        ranges_mm: NDArray[np.float64],
    ) -> None:
        starts = self._segments_mm[:, 0:2]
        ends = self._segments_mm[:, 2:4]
        low = np.minimum(starts, ends) - origin
        high = np.maximum(starts, ends) - origin
        is_near = np.all((low <= max_range_mm) & (high >= -max_range_mm), axis=1)
        if not is_near.any():
            return

        offsets = starts[is_near] - origin
        edges = ends[is_near] - starts[is_near]
        denominator = _cross(directions[:, None, :], edges[None, :, :])
        is_crossing = np.abs(denominator) > PARALLEL_EPSILON
        safe = np.where(is_crossing, denominator, 1.0)
        along_beam = _cross(offsets[None, :, :], edges[None, :, :]) / safe
        along_edge = _cross(offsets[None, :, :], directions[:, None, :]) / safe
        is_hit = is_crossing & (along_beam >= 0.0) & (along_edge >= 0.0) & (along_edge <= 1.0)
        hit_ranges_mm = np.where(is_hit, along_beam, np.inf).min(axis=1)
        np.minimum(ranges_mm, hit_ranges_mm, out=ranges_mm)

    def _cast_points(
        self,
        origin: NDArray[np.float64],
        beam_angles_deg: NDArray[np.float64],
        directions: NDArray[np.float64],
        max_range_mm: float,
        ranges_mm: NDArray[np.float64],
    ) -> None:
        offsets = self._points_mm - origin
        distances_mm = np.hypot(offsets[:, 0], offsets[:, 1])
        # The cell of a point just out of range can still reach into the range.
        is_near = distances_mm <= max_range_mm + POINT_REACH_MM
        offsets = offsets[is_near]
        distances_mm = distances_mm[is_near]

        beam_count = len(beam_angles_deg)
        spacing_deg = beam_angles_deg[1] - beam_angles_deg[0] if beam_count > 1 else FULL_TURN_DEG
        nearest_indices = self._nearest_beams(offsets, beam_angles_deg, spacing_deg)
        window_steps = self._beam_window(distances_mm, spacing_deg)

        # A window can pass the seam behind the laser and come back in at the other end of the
        # scan, so each window is also placed one turn before and one turn after.
        turn_steps = round(FULL_TURN_DEG / spacing_deg)
        placements = (-turn_steps, 0, turn_steps)
        nearest_indices = np.concatenate([nearest_indices + shift for shift in placements])
        window_steps = np.tile(window_steps, len(placements))
        offsets = np.tile(offsets, (len(placements), 1))

        # A cell whose window is wholly outside the scan, such as behind the laser, adds no pair.
        is_in_scan = (nearest_indices + window_steps >= 0) & (
            nearest_indices - window_steps < beam_count
        )
        offsets = offsets[is_in_scan]
        point_indices, beam_indices = self._candidate_pairs(
            nearest_indices[is_in_scan], window_steps[is_in_scan]
        )
        is_inside = (beam_indices >= 0) & (beam_indices < beam_count)
        point_indices = point_indices[is_inside]
        beam_indices = beam_indices[is_inside]
        entry_mm = self._cell_entry(offsets[point_indices], directions[beam_indices])
        np.minimum.at(ranges_mm, beam_indices, entry_mm)

    def _nearest_beams(
        self,
        offsets: NDArray[np.float64],
        beam_angles_deg: NDArray[np.float64],
        spacing_deg: float,
    ) -> NDArray[np.int64]:
        """Index of the beam nearest to each point. Negative or past the end when out of the scan.

        Angles are measured from the scan centre, so the wrap to the next turn falls behind the
        laser. Measured from the first beam, a point just before it would wrap to the far end.
        """
        centre_deg = (beam_angles_deg[0] + beam_angles_deg[-1]) / 2
        point_angles_deg = np.rad2deg(np.arctan2(offsets[:, 1], offsets[:, 0]))
        half_turn_deg = FULL_TURN_DEG / 2
        from_centre_deg = (point_angles_deg - centre_deg + half_turn_deg) % FULL_TURN_DEG
        from_first_deg: NDArray[np.float64] = (
            from_centre_deg - half_turn_deg + (centre_deg - beam_angles_deg[0])
        )
        return np.rint(from_first_deg / spacing_deg).astype(np.int64)

    def _candidate_pairs(
        self, nearest_indices: NDArray[np.int64], window_steps: NDArray[np.int64]
    ) -> tuple[NDArray[np.int64], NDArray[np.int64]]:
        """One (point, beam) pair per beam in the window of each point, in a single array pass.

        Example: windows [1, 0] around beams [10, 20]
        give points [0, 0, 0, 1] and beams [9, 10, 11, 20].
        """
        pair_counts = 2 * window_steps + 1
        point_indices = np.repeat(np.arange(len(nearest_indices)), pair_counts)
        first_pair_of_point = np.cumsum(pair_counts) - pair_counts
        position_in_window = np.arange(len(point_indices)) - first_pair_of_point[point_indices]
        steps = position_in_window - window_steps[point_indices]
        return point_indices, nearest_indices[point_indices] + steps

    def _beam_window(
        self, distances_mm: NDArray[np.float64], spacing_deg: float
    ) -> NDArray[np.int64]:
        """Beams each side of the nearest one that the cell of a point can cover.

        Example: a 100 mm cell 1 m away covers 4 degrees each side, 9 beams at 0.5 degree.
        A cell that can touch or hold the laser can cover every beam, so it gets a half turn.
        """
        reach_ratio = np.minimum(POINT_REACH_MM / np.maximum(distances_mm, POINT_REACH_MM), 1.0)
        half_angle_deg: NDArray[np.float64] = np.where(
            distances_mm > POINT_REACH_MM, np.rad2deg(np.arcsin(reach_ratio)), FULL_TURN_DEG / 2
        )
        return np.ceil(half_angle_deg / spacing_deg).astype(np.int64) + ROUNDING_MARGIN_STEPS

    def _cell_entry(
        self, offsets: NDArray[np.float64], directions: NDArray[np.float64]
    ) -> NDArray[np.float64]:
        """Distance where a beam enters the axis aligned square cell of a point, inf on a miss."""
        safe = np.where(np.abs(directions) > PARALLEL_EPSILON, directions, PARALLEL_EPSILON)
        near = (offsets - POINT_HALF_WIDTH_MM) / safe
        far = (offsets + POINT_HALF_WIDTH_MM) / safe
        # Column wise, not .max(axis=1): the axis reduction was half the scan time on robomo.map.
        enter_by_axis = np.minimum(near, far)
        leave_by_axis = np.maximum(near, far)
        enter = np.maximum(enter_by_axis[:, 0], enter_by_axis[:, 1])
        leave = np.minimum(leave_by_axis[:, 0], leave_by_axis[:, 1])
        return np.where((enter <= leave) & (leave >= 0.0), np.maximum(enter, 0.0), np.inf)
