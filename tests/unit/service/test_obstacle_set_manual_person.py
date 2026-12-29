from unittest.mock import MagicMock

import numpy as np
import pytest

from nuuops_sim.model import (
    BoxPlacement,
    CartPlan,
    DuplicateObstacleError,
    ManualPersonSpec,
    ManualPlacementOutcome,
    PersonMoveRequest,
    PersonPlan,
    Pose,
    RectangleShape,
    RobotBodySpec,
    UnknownObstacleError,
    WorldModel,
)
from nuuops_sim.port import PersonMoveInput, SimEnginePort
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import (
    BodyClearance,
    ManualPerson,
    ObstacleSet,
    PeopleModel,
    WanderGoalPicker,
)

DT_S = 0.1
BODY_RADIUS_MM = 355.0
NO_WALLS = np.empty((0, 4), dtype=np.float64)
OPEN_WORLD = WorldModel(
    line_segments_mm=NO_WALLS,
    points_mm=np.empty((0, 2), dtype=np.float64),
    goals=(),
    docks=(),
    forbidden_areas=(),
    routes=(),
    min_corner_mm=(0.0, 0.0),
    max_corner_mm=(10000.0, 10000.0),
)
ROBOT_BODY = RobotBodySpec(
    footprint_length_mm=696.0,
    footprint_width_mm=500.0,
    max_linear_velocity_mm_s=500.0,
    max_reverse_velocity_mm_s=210.0,
    max_angular_velocity_deg_s=140.0,
    linear_acceleration_mm_s2=250.0,
    angular_acceleration_deg_s2=270.0,
    linear_deceleration_mm_s2=300.0,
    angular_deceleration_deg_s2=150.0,
    emergency_deceleration_mm_s2=1300.0,
    lasers=(),
)
SUBJECT = PersonPlan("person-clicked-1", 5000.0, 5000.0)
LEG_IDS = ("person-clicked-1-leg-1", "person-clicked-1-leg-2")
UP = PersonMoveRequest(0, 1)


class HeldKeys(PersonMoveInput):
    def __init__(self) -> None:
        self.request = PersonMoveRequest(0, 0)
        self.free_count = 0

    def sample(self) -> PersonMoveRequest:
        return self.request

    def release(self) -> None:
        self.request = PersonMoveRequest(0, 0)

    def claim_keys(self) -> None:
        pass

    def free_keys(self) -> None:
        self.free_count += 1
        self.request = PersonMoveRequest(0, 0)


class Rig:
    def __init__(self) -> None:
        seeds = SeedSource(1)
        picker = WanderGoalPicker(OPEN_WORLD, BODY_RADIUS_MM, seeds.random_for("wander"))
        engine = MagicMock(spec=SimEnginePort)
        engine.true_pose.return_value = Pose(1000.0, 1000.0, 0.0)
        self.keys = HeldKeys()
        self.person = ManualPerson(
            self.keys,
            BodyClearance(OPEN_WORLD, BODY_RADIUS_MM),
            engine,
            ROBOT_BODY,
            ManualPersonSpec(BODY_RADIUS_MM),
            seeds.random_for("walked person"),
        )
        self.obstacles = ObstacleSet(
            PeopleModel((), NO_WALLS, seeds.random_for("people"), BODY_RADIUS_MM, picker),
            self.person,
        )

    def ids(self) -> list[str]:
        return [pose.obstacle_id for pose in self.obstacles.obstacle_poses()]


@pytest.fixture
def rig():
    return Rig()


@pytest.fixture
def placed(rig):
    assert rig.obstacles.place_manual_person(SUBJECT) is ManualPlacementOutcome.PLACED
    return rig


def test_the_engine_gets_two_legs_and_no_body(placed):
    # The laser must see two legs. A body circle would hide the gap between them.
    assert placed.ids() == list(LEG_IDS)


def test_plan_of_knows_the_body_id_and_not_the_legs(placed):
    assert placed.obstacles.plan_of(SUBJECT.person_id) is SUBJECT
    for leg_id in LEG_IDS:
        assert placed.obstacles.plan_of(leg_id) is None


def test_a_second_person_is_refused_while_the_first_one_stands(placed):
    second = PersonPlan("person-clicked-2", 8000.0, 8000.0)

    assert placed.obstacles.place_manual_person(second) is ManualPlacementOutcome.ALREADY_PLACED
    assert placed.ids() == list(LEG_IDS)


@pytest.mark.parametrize(
    "taken",
    [
        BoxPlacement("person-clicked-1", Pose(8000.0, 8000.0, 0.0), RectangleShape(400.0, 400.0)),
        BoxPlacement(LEG_IDS[0], Pose(8000.0, 8000.0, 0.0), RectangleShape(400.0, 400.0)),
        PersonPlan(LEG_IDS[1], 8000.0, 8000.0),
    ],
    ids=["body id", "first leg id", "second leg id"],
)
def test_placement_is_refused_when_one_of_its_three_ids_is_in_use(rig, taken):
    rig.obstacles.add(taken)

    with pytest.raises(DuplicateObstacleError):
        rig.obstacles.place_manual_person(SUBJECT)
    assert rig.person.plan is None


@pytest.mark.parametrize("taken_id", [SUBJECT.person_id, *LEG_IDS])
def test_no_obstacle_can_take_an_id_of_the_placed_person(placed, taken_id):
    plans = (
        BoxPlacement(taken_id, Pose(8000.0, 8000.0, 0.0), RectangleShape(400.0, 400.0)),
        PersonPlan(taken_id, 8000.0, 8000.0),
        CartPlan(taken_id, ((0.0, 0.0), (5000.0, 0.0)), 1000.0, RectangleShape(1200.0, 600.0)),
    )
    for plan in plans:
        with pytest.raises(DuplicateObstacleError):
            placed.obstacles.add(plan)
    assert placed.ids() == list(LEG_IDS)


def test_removal_by_the_body_id_takes_the_body_and_both_legs(placed):
    placed.keys.request = UP

    placed.obstacles.remove(SUBJECT.person_id)

    assert placed.ids() == []
    assert placed.obstacles.plan_of(SUBJECT.person_id) is None
    assert placed.keys.free_count == 1
    # The ids are free again.
    assert placed.obstacles.place_manual_person(SUBJECT) is ManualPlacementOutcome.PLACED


def test_a_leg_cannot_be_removed_alone(placed):
    with pytest.raises(UnknownObstacleError):
        placed.obstacles.remove(LEG_IDS[0])
    assert placed.ids() == list(LEG_IDS)


def test_the_person_is_not_one_of_the_wandering_people(placed):
    # With no key held it must stand. A wandering person picks a goal and walks.
    start_poses = placed.obstacles.obstacle_poses()

    for _ in range(50):
        placed.obstacles.step(DT_S)

    assert placed.obstacles.obstacle_poses() == start_poses


def test_step_walks_the_person_with_the_held_keys(placed):
    placed.keys.request = UP

    placed.obstacles.step(DT_S)

    state = placed.person.state()
    assert (state.x_mm, state.y_mm) == pytest.approx((5000.0, 5040.0))


def test_a_box_in_the_set_stops_the_walk(placed):
    placed.obstacles.add(
        BoxPlacement("box", Pose(5000.0, 5600.0, 0.0), RectangleShape(400.0, 400.0))
    )
    placed.keys.request = UP

    for _ in range(20):
        placed.obstacles.step(DT_S)

    # The near side of the box is at y = 5400 mm.
    state = placed.person.state()
    assert 5400.0 - BODY_RADIUS_MM - 40.0 < state.y_mm <= 5400.0 - BODY_RADIUS_MM


def test_placement_on_a_box_is_refused(rig):
    rig.obstacles.add(BoxPlacement("box", Pose(5000.0, 5000.0, 0.0), RectangleShape(400.0, 400.0)))

    assert rig.obstacles.place_manual_person(SUBJECT) is ManualPlacementOutcome.BLOCKED
    assert rig.ids() == ["box"]


def test_a_set_without_a_key_walked_person_cannot_place_one():
    seeds = SeedSource(1)
    picker = WanderGoalPicker(OPEN_WORLD, BODY_RADIUS_MM, seeds.random_for("wander"))
    obstacles = ObstacleSet(
        PeopleModel((), NO_WALLS, seeds.random_for("people"), BODY_RADIUS_MM, picker)
    )

    with pytest.raises(RuntimeError, match="without a key-walked person"):
        obstacles.place_manual_person(SUBJECT)
