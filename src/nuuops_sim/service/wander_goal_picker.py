import math

from numpy.random import Generator  # noqa: TID251 (type only, the stream is injected)

from nuuops_sim.model import WorldModel
from nuuops_sim.service.occupancy_grid import OccupancyGrid

# Assumed until walking records exist (T080). A leg under 1 m looks like standing still, and
# 10 m is about how far a person walks straight in a hall before turning.
MIN_LEG_MM = 1000.0
MAX_LEG_MM = 10000.0
# Bounds the work of one pick. A person with no free direction in this many draws gets no
# goal, and the caller tries again on a later tick.
PICK_ATTEMPT_LIMIT = 16
FULL_TURN_RAD = 2.0 * math.pi
# Half a cell, so a ray does not step over a wall line that crosses a cell corner.
SAMPLES_PER_CELL = 2


class WanderGoalPicker:
    """Picks the next point of a wandering person: random, with room to stand, in plain sight.

    pysocialforce walks straight at the goal and plans no way around walls, so a goal behind a
    wall would trap the person there. Boxes are not known here: a person held up by one gets a
    new goal from the leg time limit in PeopleModel.

    A goal can be in a forbidden area.
    """

    def __init__(
        self, world: WorldModel, person_radius_mm: float, random_stream: Generator
    ) -> None:
        walking_world = world.without_forbidden_areas()
        self._walls = OccupancyGrid(walking_world, 0.0)
        # The grid inflates from cell to cell, so a free cell can be up to one cell closer
        # to a wall than the radius. One more cell keeps the full radius free.
        self._standing_room = OccupancyGrid(
            walking_world, person_radius_mm + self._walls.cell_size_mm
        )
        self._random_stream = random_stream
        self._sample_step_mm = self._walls.cell_size_mm / SAMPLES_PER_CELL

    def pick(self, x_mm: float, y_mm: float) -> tuple[float, float] | None:
        """A point MIN_LEG_MM to MAX_LEG_MM away, or None when no draw finds one."""
        for _ in range(PICK_ATTEMPT_LIMIT):
            heading_rad = self._random_stream.uniform(0.0, FULL_TURN_RAD)
            leg_range_mm = self._leg_range_mm(x_mm, y_mm, heading_rad)
            if leg_range_mm is None:
                continue

            leg_mm = self._random_stream.uniform(*leg_range_mm)
            return (
                x_mm + leg_mm * math.cos(heading_rad),
                y_mm + leg_mm * math.sin(heading_rad),
            )
        return None

    def _leg_range_mm(
        self, x_mm: float, y_mm: float, heading_rad: float
    ) -> tuple[float, float] | None:
        """Shortest and longest leg along heading_rad that end with room to stand.

        Other people can push a person closer to a wall than its radius. Such a person may
        walk out of that zone, so the legs start at the first sample with room and end before
        the next sample without room. A wall ends the ray at any distance.
        """
        first_room_mm: float | None = None
        last_room_mm = 0.0
        sample_count = math.floor(MAX_LEG_MM / self._sample_step_mm)
        for index in range(1, sample_count + 1):
            distance_mm = index * self._sample_step_mm
            sample_x_mm = x_mm + distance_mm * math.cos(heading_rad)
            sample_y_mm = y_mm + distance_mm * math.sin(heading_rad)
            if self._walls.is_blocked(sample_x_mm, sample_y_mm):
                break
            if not self._standing_room.is_blocked(sample_x_mm, sample_y_mm):
                first_room_mm = first_room_mm or distance_mm
                last_room_mm = distance_mm
            elif first_room_mm is not None:
                break

        if first_room_mm is None or last_room_mm < MIN_LEG_MM:
            return None
        return max(first_room_mm, MIN_LEG_MM), last_room_mm
