from dataclasses import dataclass, replace

import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model.dock import Dock
from nuuops_sim.model.forbidden_area import ForbiddenArea
from nuuops_sim.model.goal import Goal
from nuuops_sim.model.read_only_array import read_only_copy
from nuuops_sim.model.route import Route

LINE_COLUMNS = 4
POINT_COLUMNS = 2
TABLE_DIMENSIONS = 2


def _check_shape(name: str, values: NDArray[np.float64], columns: int) -> None:
    if values.ndim == TABLE_DIMENSIONS and values.shape[1] == columns:
        return
    msg = f"{name} must have shape (N, {columns}), got {values.shape}"
    raise ValueError(msg)


@dataclass(frozen=True, slots=True, eq=False)
class WorldModel:
    line_segments_mm: NDArray[np.float64]
    points_mm: NDArray[np.float64]
    goals: tuple[Goal, ...]
    docks: tuple[Dock, ...]
    forbidden_areas: tuple[ForbiddenArea, ...]
    routes: tuple[Route, ...]
    min_corner_mm: tuple[float, float]
    max_corner_mm: tuple[float, float]

    def __post_init__(self) -> None:
        _check_shape("line_segments_mm", self.line_segments_mm, LINE_COLUMNS)
        _check_shape("points_mm", self.points_mm, POINT_COLUMNS)
        object.__setattr__(self, "line_segments_mm", read_only_copy(self.line_segments_mm))
        object.__setattr__(self, "points_mm", read_only_copy(self.points_mm))

    def goal(self, name: str) -> Goal:
        for goal in self.goals:
            if goal.name == name:
                return goal
        msg = f"unknown goal {name!r}, known goals: {sorted(self.goal_names())}"
        raise KeyError(msg)

    def route(self, name: str) -> Route:
        for route in self.routes:
            if route.name == name:
                return route
        msg = f"unknown route {name!r}, known routes: {sorted(r.name for r in self.routes)}"
        raise KeyError(msg)

    def goal_names(self) -> tuple[str, ...]:
        return tuple(goal.name for goal in self.goals)

    def without_forbidden_areas(self) -> "WorldModel":
        """The world as people use it. Forbidden areas are a rule for the robot only."""
        return replace(self, forbidden_areas=())
