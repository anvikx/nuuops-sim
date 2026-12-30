import math
from collections.abc import Iterable

from nuuops_sim.model import CircleShape, ObstaclePose, OutlineShape, WorldModel
from nuuops_sim.service.occupancy_grid import DEFAULT_CELL_SIZE_MM, OccupancyGrid

# A straight step is checked at points this far apart at most. Between two clear points the
# body can cut into a corner by MAX_SAMPLE_STEP_MM ** 2 / (8 * body radius) at most: 1.3 mm
# for a 250 mm body.
MAX_SAMPLE_STEP_MM = 50.0


class BodyClearance:
    """Tells where the body circle of a person fits: off the walls and off every obstacle.

    A person can stand in a forbidden area.
    """

    def __init__(self, world: WorldModel, body_radius_mm: float) -> None:
        self._body_radius_mm = body_radius_mm
        # The grid inflates from cell to cell, so a free cell can be up to one cell closer
        # to a wall than the radius. One more cell keeps the full radius free.
        self._standing_room = OccupancyGrid(
            world.without_forbidden_areas(), body_radius_mm + DEFAULT_CELL_SIZE_MM
        )

    def has_room(self, x_mm: float, y_mm: float, obstacles: Iterable[ObstaclePose]) -> bool:
        if self._standing_room.is_blocked(x_mm, y_mm):
            return False
        return not any(self.touches(x_mm, y_mm, obstacle) for obstacle in obstacles)

    def is_step_clear(
        self,
        start_mm: tuple[float, float],
        end_mm: tuple[float, float],
        obstacles: Iterable[ObstaclePose],
    ) -> bool:
        """True when the body has room at every checked point of the straight step.

        An obstacle that overlaps the body at the start does not block a step that ends
        farther from it. A cart or the robot can move onto the body, and the body must be
        able to leave.
        """
        blocking = tuple(
            obstacle for obstacle in obstacles if not self._is_leaving(start_mm, end_mm, obstacle)
        )
        sample_count = max(math.ceil(math.dist(start_mm, end_mm) / MAX_SAMPLE_STEP_MM), 1)
        for sample_index in range(1, sample_count + 1):
            ratio = sample_index / sample_count
            x_mm = start_mm[0] + (end_mm[0] - start_mm[0]) * ratio
            y_mm = start_mm[1] + (end_mm[1] - start_mm[1]) * ratio
            if not self.has_room(x_mm, y_mm, blocking):
                return False
        return True

    def touches(self, x_mm: float, y_mm: float, obstacle: ObstaclePose) -> bool:
        """True when the body circle at the point overlaps the obstacle."""
        return circle_overlaps(x_mm, y_mm, self._body_radius_mm, obstacle)

    def _is_leaving(
        self, start_mm: tuple[float, float], end_mm: tuple[float, float], obstacle: ObstaclePose
    ) -> bool:
        if not self.touches(*start_mm, obstacle):
            return False
        return _edge_distance_mm(*end_mm, obstacle) > _edge_distance_mm(*start_mm, obstacle)


def circle_overlaps(x_mm: float, y_mm: float, radius_mm: float, obstacle: ObstaclePose) -> bool:
    """True when the circle about the point overlaps the obstacle."""
    return _edge_distance_mm(x_mm, y_mm, obstacle) < radius_mm


def _edge_distance_mm(x_mm: float, y_mm: float, obstacle: ObstaclePose) -> float:
    """Distance from the point to the obstacle edge. It is negative inside the obstacle.

    An uneven outline counts as the circle around it.
    """
    offset_x_mm = x_mm - obstacle.x_mm
    offset_y_mm = y_mm - obstacle.y_mm
    shape = obstacle.shape
    if isinstance(shape, CircleShape):
        return math.hypot(offset_x_mm, offset_y_mm) - shape.radius_mm

    if isinstance(shape, OutlineShape):
        # The circle around the outline: never farther than the true edge.
        return math.hypot(offset_x_mm, offset_y_mm) - shape.outer_radius_mm

    heading_rad = math.radians(obstacle.heading_deg)
    along_mm = offset_x_mm * math.cos(heading_rad) + offset_y_mm * math.sin(heading_rad)
    across_mm = -offset_x_mm * math.sin(heading_rad) + offset_y_mm * math.cos(heading_rad)
    past_length_mm = abs(along_mm) - shape.length_mm / 2.0
    past_width_mm = abs(across_mm) - shape.width_mm / 2.0
    outside_mm = math.hypot(max(past_length_mm, 0.0), max(past_width_mm, 0.0))
    inside_mm = min(max(past_length_mm, past_width_mm), 0.0)
    return outside_mm + inside_mm
