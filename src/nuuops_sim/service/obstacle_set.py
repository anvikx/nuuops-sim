from typing import assert_never

import numpy as np

from nuuops_sim.model import (
    BoxPlacement,
    CartPlan,
    DuplicateObstacleError,
    ObstaclePlan,
    ObstaclePose,
    PersonPlan,
)
from nuuops_sim.port import ObstacleTarget
from nuuops_sim.service.cart_motion import CartMotion
from nuuops_sim.service.people_model import WALL_COLUMN_COUNT, PeopleModel


class ObstacleSet(ObstacleTarget):
    """Every obstacle that is not on the map: people, boxes and carts, with one id space.

    People walk around boxes. Carts and boxes do not react to anything.
    """

    def __init__(self, people: PeopleModel) -> None:
        self._people = people
        self._boxes: dict[str, BoxPlacement] = {}
        self._carts: dict[str, CartMotion] = {}

    def add(self, plan: ObstaclePlan) -> None:
        match plan:
            case BoxPlacement(obstacle_id=obstacle_id):
                self._require_new_id(obstacle_id)
                self._boxes[obstacle_id] = plan
                self._update_people_walls()
            case PersonPlan(person_id=person_id):
                self._require_new_id(person_id)
                self._people.add(plan)
            case CartPlan(obstacle_id=obstacle_id):
                self._require_new_id(obstacle_id)
                self._carts[obstacle_id] = CartMotion(plan)
            case _:
                assert_never(plan)

    def remove(self, obstacle_id: str) -> None:
        if self._boxes.pop(obstacle_id, None) is not None:
            self._update_people_walls()
            return
        if self._carts.pop(obstacle_id, None) is not None:
            return
        self._people.remove(obstacle_id)

    def plan_of(self, obstacle_id: str) -> ObstaclePlan | None:
        if obstacle_id in self._boxes:
            return self._boxes[obstacle_id]
        if obstacle_id in self._carts:
            return self._carts[obstacle_id].plan
        return self._people.plan_of(obstacle_id)

    def step(self, dt_s: float) -> None:
        self._people.step(dt_s)
        for cart in self._carts.values():
            cart.step(dt_s)

    def obstacle_poses(self) -> tuple[ObstaclePose, ...]:
        return (
            *self._people.obstacle_poses(),
            *(box.obstacle_pose() for box in self._boxes.values()),
            *(cart.obstacle_pose() for cart in self._carts.values()),
        )

    def _require_new_id(self, obstacle_id: str) -> None:
        if self.plan_of(obstacle_id) is not None:
            raise DuplicateObstacleError(obstacle_id)

    def _update_people_walls(self) -> None:
        self._people.set_added_walls(
            np.vstack(
                [
                    np.empty((0, WALL_COLUMN_COUNT), dtype=np.float64),
                    *(box.side_segments_mm() for box in self._boxes.values()),
                ]
            )
        )
