from collections.abc import Sequence

import numpy as np
from numpy.random import Generator  # noqa: TID251 (type only, the stream is injected)
from numpy.typing import NDArray
from pysocialforce import Simulator

from nuuops_sim.model import CircleShape, ObstaclePose, Person, PersonPlan, UnknownObstacleError

MM_PER_M = 1000.0
# TODO(T080): fit the walking speed range from FLAB records; the design allows no guessed
# numbers, so this range is a placeholder until recorded data exists.
MIN_WALKING_SPEED_M_S = 0.8
MAX_WALKING_SPEED_M_S = 1.4

COLUMN_X_M = 0
COLUMN_Y_M = 1
COLUMN_VELOCITY_X_M_S = 2
COLUMN_VELOCITY_Y_M_S = 3
COLUMN_GOAL_X_M = 4
COLUMN_GOAL_Y_M = 5
STATE_COLUMNS = 6
VELOCITY_COLUMNS = slice(COLUMN_VELOCITY_X_M_S, COLUMN_VELOCITY_Y_M_S + 1)
WALL_COLUMN_COUNT = 4
# A circle looks the same at any heading.
PERSON_HEADING_DEG = 0.0

# Input wall columns are x1, y1, x2, y2. pysocialforce wants x1, x2, y1, y2.
WALL_COLUMN_ORDER = [0, 2, 1, 3]
# Same density as the pysocialforce default "resolution" config.
WALL_POINTS_PER_M = 10.0
MIN_POINTS_PER_WALL = 2


class PeopleModel:
    """Walking crowd driven by pysocialforce, exposed in mm and mm/s.

    People can join and leave between steps. pysocialforce has no call for that, so the
    model gives it a new state array and keeps its speed caps in the same row order.
    """

    def __init__(
        self,
        plans: Sequence[PersonPlan],
        wall_segments_mm: NDArray[np.float64],
        random_stream: Generator,
        person_radius_mm: float,
    ) -> None:
        self._plans = list(plans)
        self._map_walls_mm = wall_segments_mm
        self._random_stream = random_stream
        self._person_radius_mm = person_radius_mm
        self._crowd = Simulator(
            state=self._start_rows_m(self._plans),
            groups=self._group_indices(),
        )
        self.set_added_walls(np.empty((0, WALL_COLUMN_COUNT), dtype=np.float64))

    def add(self, plan: PersonPlan) -> None:
        """Puts a person at the start of the plan. The caller makes sure the id is new."""
        new_row = self._start_rows_m((plan,))
        peds = self._crowd.peds
        # The setter computes initial_speeds only once, and the speed cap of each row
        # comes from it. Give the new row its own cap before the state grows.
        peds.initial_speeds = np.concatenate(
            (peds.initial_speeds, np.linalg.norm(new_row[:, VELOCITY_COLUMNS], axis=1))
        )
        self._plans.append(plan)
        self._replace_state(np.vstack((self._state_m()[:, :STATE_COLUMNS], new_row)))

    def remove(self, person_id: str) -> None:
        index = self._index_of(person_id)
        peds = self._crowd.peds
        peds.initial_speeds = np.delete(peds.initial_speeds, index)
        del self._plans[index]
        self._replace_state(np.delete(self._state_m()[:, :STATE_COLUMNS], index, axis=0))

    def plan_of(self, person_id: str) -> PersonPlan | None:
        return next((plan for plan in self._plans if plan.person_id == person_id), None)

    def set_added_walls(self, wall_segments_mm: NDArray[np.float64]) -> None:
        """Walls people walk around in addition to the map walls, as x1, y1, x2, y2 rows."""
        all_walls_mm = np.vstack((self._map_walls_mm, wall_segments_mm))
        self._crowd.env._obstacles = _wall_points_m(_wall_segments_m(all_walls_mm))  # noqa: SLF001

    def step(self, dt_s: float) -> None:
        # pysocialforce integrates with its own step_width (default 1.0 s) and has no
        # per-call argument. Set it to dt_s before every step so one call is exactly
        # one tick. It is read each step, so a changed dt_s also takes effect.
        if not self._plans:
            return
        self._crowd.peds.step_width = dt_s
        self._crowd.step_once()
        self._drop_state_history()

    def people(self) -> tuple[Person, ...]:
        state = self._state_m()
        return tuple(
            Person(
                person_id=plan.person_id,
                x_mm=row[COLUMN_X_M] * MM_PER_M,
                y_mm=row[COLUMN_Y_M] * MM_PER_M,
                velocity_x_mm_s=row[COLUMN_VELOCITY_X_M_S] * MM_PER_M,
                velocity_y_mm_s=row[COLUMN_VELOCITY_Y_M_S] * MM_PER_M,
                radius_mm=self._person_radius_mm,
            )
            for plan, row in zip(self._plans, state, strict=True)
        )

    def obstacle_poses(self) -> tuple[ObstaclePose, ...]:
        return tuple(
            ObstaclePose(
                obstacle_id=person.person_id,
                x_mm=person.x_mm,
                y_mm=person.y_mm,
                heading_deg=PERSON_HEADING_DEG,
                shape=CircleShape(person.radius_mm),
            )
            for person in self.people()
        )

    def _state_m(self) -> NDArray[np.float64]:
        return np.asarray(self._crowd.peds.state, dtype=np.float64)

    def _index_of(self, person_id: str) -> int:
        for index, plan in enumerate(self._plans):
            if plan.person_id == person_id:
                return index
        raise UnknownObstacleError(person_id)

    def _replace_state(self, state_m: NDArray[np.float64]) -> None:
        # Group members are row indices, so they change with the rows.
        self._crowd.peds.update(state_m, self._group_indices())
        self._drop_state_history()

    def _drop_state_history(self) -> None:
        # pysocialforce appends a copy of the whole state on every step. Left alone,
        # a long run grows memory without bound and nothing here reads the history.
        self._crowd.peds.ped_states.clear()
        self._crowd.peds.group_states.clear()

    def _start_rows_m(self, plans: Sequence[PersonPlan]) -> NDArray[np.float64]:
        # pysocialforce caps speed at 1.3 times the initial speed, so a person with a
        # zero initial velocity would never move. The initial velocity points at the
        # goal with the drawn walking speed.
        state = np.zeros((len(plans), STATE_COLUMNS), dtype=np.float64)
        speeds_m_s = self._random_stream.uniform(
            MIN_WALKING_SPEED_M_S, MAX_WALKING_SPEED_M_S, size=len(plans)
        )
        for index, plan in enumerate(plans):
            start_m = np.array([plan.start_x_mm, plan.start_y_mm]) / MM_PER_M
            goal_m = np.array([plan.goal_x_mm, plan.goal_y_mm]) / MM_PER_M
            state[index, COLUMN_X_M : COLUMN_Y_M + 1] = start_m
            state[index, COLUMN_GOAL_X_M : COLUMN_GOAL_Y_M + 1] = goal_m
            state[index, VELOCITY_COLUMNS] = _unit_direction(start_m, goal_m) * speeds_m_s[index]
        return state

    def _group_indices(self) -> list[list[int]]:
        members: dict[str, list[int]] = {}
        for index, plan in enumerate(self._plans):
            if plan.group_id is not None:
                members.setdefault(plan.group_id, []).append(index)
        return list(members.values())


def _unit_direction(
    start_m: NDArray[np.float64], goal_m: NDArray[np.float64]
) -> NDArray[np.float64]:
    offset_m = goal_m - start_m
    length_m = float(np.linalg.norm(offset_m))
    if length_m == 0.0:
        return np.zeros(2, dtype=np.float64)
    return np.asarray(offset_m / length_m, dtype=np.float64)


def _wall_segments_m(wall_segments_mm: NDArray[np.float64]) -> NDArray[np.float64]:
    return np.asarray(wall_segments_mm[:, WALL_COLUMN_ORDER] / MM_PER_M, dtype=np.float64)


def _wall_points_m(wall_segments_m: NDArray[np.float64]) -> list[NDArray[np.float64]]:
    # pysocialforce (scene.py EnvState.obstacles) samples int(length_m * 10) points per
    # wall: 0 points below 0.1 m (an empty array that makes np.vstack fail) and 1 point
    # below 0.2 m (the far end is lost). Sample here with at least both end points so
    # no wall is dropped. The setter cannot take points, so the list is assigned
    # directly. pysocialforce reads it through get_obstacles on every step.
    lines = []
    for start_x_m, end_x_m, start_y_m, end_y_m in wall_segments_m:
        length_m = float(np.hypot(end_x_m - start_x_m, end_y_m - start_y_m))
        count = max(MIN_POINTS_PER_WALL, int(length_m * WALL_POINTS_PER_M))
        lines.append(
            np.column_stack(
                (np.linspace(start_x_m, end_x_m, count), np.linspace(start_y_m, end_y_m, count))
            )
        )
    return lines
