from collections.abc import Sequence

import numpy as np
from numpy.random import Generator  # noqa: TID251 (type only, the stream is injected)
from numpy.typing import NDArray
from pysocialforce import Simulator

from nuuops_sim.model import ObstaclePose, Person
from nuuops_sim.service.person_plan import PersonPlan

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

# Input wall columns are x1, y1, x2, y2. pysocialforce wants x1, x2, y1, y2.
WALL_COLUMN_ORDER = [0, 2, 1, 3]
# Same density as the pysocialforce default "resolution" config.
WALL_POINTS_PER_M = 10.0
MIN_POINTS_PER_WALL = 2


class PeopleModel:
    """Walking crowd driven by pysocialforce, exposed in mm and mm/s."""

    def __init__(
        self,
        plans: Sequence[PersonPlan],
        wall_segments_mm: NDArray[np.float64],
        random_stream: Generator,
        person_radius_mm: float,
    ) -> None:
        self._plans = tuple(plans)
        self._person_radius_mm = person_radius_mm
        self._crowd = Simulator(
            state=self._initial_state_m(random_stream),
            groups=self._group_indices(),
        )
        self._crowd.env._obstacles = _wall_points_m(_wall_segments_m(wall_segments_mm))  # noqa: SLF001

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
                radius_mm=person.radius_mm,
            )
            for person in self.people()
        )

    def _state_m(self) -> NDArray[np.float64]:
        return np.asarray(self._crowd.peds.state, dtype=np.float64)

    def _drop_state_history(self) -> None:
        # pysocialforce appends a copy of the whole state on every step. Left alone,
        # a long run grows memory without bound and nothing here reads the history.
        self._crowd.peds.ped_states.clear()
        self._crowd.peds.group_states.clear()

    def _initial_state_m(self, random_stream: Generator) -> NDArray[np.float64]:
        # pysocialforce caps speed at 1.3 times the initial speed, so a person with a
        # zero initial velocity would never move. The initial velocity points at the
        # goal with the drawn walking speed.
        state = np.zeros((len(self._plans), STATE_COLUMNS), dtype=np.float64)
        speeds_m_s = random_stream.uniform(
            MIN_WALKING_SPEED_M_S, MAX_WALKING_SPEED_M_S, size=len(self._plans)
        )
        for index, plan in enumerate(self._plans):
            start_m = np.array([plan.start_x_mm, plan.start_y_mm]) / MM_PER_M
            goal_m = np.array([plan.goal_x_mm, plan.goal_y_mm]) / MM_PER_M
            state[index, COLUMN_X_M : COLUMN_Y_M + 1] = start_m
            state[index, COLUMN_GOAL_X_M : COLUMN_GOAL_Y_M + 1] = goal_m
            state[index, COLUMN_VELOCITY_X_M_S : COLUMN_VELOCITY_Y_M_S + 1] = (
                _unit_direction(start_m, goal_m) * speeds_m_s[index]
            )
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
