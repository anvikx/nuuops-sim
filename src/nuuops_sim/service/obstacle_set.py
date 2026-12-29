from typing import assert_never

import numpy as np

from nuuops_sim.model import (
    BoxPlacement,
    CartPlan,
    DuplicateObstacleError,
    ManualPlacementOutcome,
    ObstaclePlan,
    ObstaclePose,
    PersonPlan,
    WalkingSpeedChange,
)
from nuuops_sim.port import ManualPersonTarget, ObstacleTarget
from nuuops_sim.service.cart_motion import CartMotion
from nuuops_sim.service.manual_person import ManualPerson
from nuuops_sim.service.people_model import WALL_COLUMN_COUNT, PeopleModel


class ObstacleSet(ObstacleTarget, ManualPersonTarget):
    """Every obstacle that is not on the map: people, boxes and carts, with one id space.

    People walk around boxes. Carts and boxes do not react to anything. The key-walked
    person keeps its body off all of them, and none of them gives way to it. Its id and
    its two leg ids are in the same id space.
    """

    def __init__(self, people: PeopleModel, manual_person: ManualPerson | None = None) -> None:
        self._people = people
        self._manual_person = manual_person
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

    def place_manual_person(self, plan: PersonPlan) -> ManualPlacementOutcome:
        manual_person = self._require_manual_person()
        for obstacle_id in (plan.person_id, *ManualPerson.leg_ids_of(plan.person_id)):
            self._require_new_id(obstacle_id)
        return manual_person.place(plan, self._placed_poses())

    def walking_speed_mm_s(self) -> float:
        return self._require_manual_person().walking_speed_mm_s

    def change_walking_speed(self, change: WalkingSpeedChange) -> None:
        self._require_manual_person().change_walking_speed(change)

    def remove(self, obstacle_id: str) -> None:
        if self._manual_person is not None and self._is_manual_person(obstacle_id):
            self._manual_person.remove()
            return
        if self._boxes.pop(obstacle_id, None) is not None:
            self._update_people_walls()
            return
        if self._carts.pop(obstacle_id, None) is not None:
            return
        self._people.remove(obstacle_id)

    def plan_of(self, obstacle_id: str) -> ObstaclePlan | None:
        if self._is_manual_person(obstacle_id):
            return self._manual_plan()
        if obstacle_id in self._boxes:
            return self._boxes[obstacle_id]
        if obstacle_id in self._carts:
            return self._carts[obstacle_id].plan
        return self._people.plan_of(obstacle_id)

    def step(self, dt_s: float) -> None:
        self._people.step(dt_s)
        for cart in self._carts.values():
            cart.step(dt_s)
        # Last, so its body is checked against where the others are in this tick.
        if self._manual_person is not None:
            self._manual_person.step(dt_s, self._placed_poses())

    def obstacle_poses(self) -> tuple[ObstaclePose, ...]:
        """What the engine shows and the lasers see: the key-walked person as two legs."""
        if self._manual_person is None:
            return self._placed_poses()
        return (*self._placed_poses(), *self._manual_person.leg_poses())

    def _placed_poses(self) -> tuple[ObstaclePose, ...]:
        return (
            *self._people.obstacle_poses(),
            *(box.obstacle_pose() for box in self._boxes.values()),
            *(cart.obstacle_pose() for cart in self._carts.values()),
        )

    def _require_manual_person(self) -> ManualPerson:
        if self._manual_person is None:
            msg = "this obstacle set was built without a key-walked person"
            raise RuntimeError(msg)
        return self._manual_person

    def _manual_plan(self) -> PersonPlan | None:
        return None if self._manual_person is None else self._manual_person.plan

    def _is_manual_person(self, obstacle_id: str) -> bool:
        manual_plan = self._manual_plan()
        return manual_plan is not None and manual_plan.person_id == obstacle_id

    def _require_new_id(self, obstacle_id: str) -> None:
        if self.plan_of(obstacle_id) is not None:
            raise DuplicateObstacleError(obstacle_id)
        manual_plan = self._manual_plan()
        if manual_plan is None:
            return
        # The engine knows each leg by its id, so no other obstacle may take one.
        if obstacle_id in ManualPerson.leg_ids_of(manual_plan.person_id):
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
