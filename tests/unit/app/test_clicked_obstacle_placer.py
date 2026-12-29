import logging

import pytest

from nuuops_sim.app.clicked_obstacle_placer import (
    CLICKED_BOX_SHAPE,
    CLICKED_CART_SHAPE,
    CLICKED_CART_SPEED_MM_S,
    ClickedObstaclePlacer,
)
from nuuops_sim.engine import Placement, PlacementKind
from nuuops_sim.model import (
    BoxPlacement,
    CartPathEnd,
    CartPlan,
    DuplicateObstacleError,
    ManualPlacementOutcome,
    ObstaclePlan,
    PersonPlan,
    Pose,
    WalkingSpeedChange,
)
from nuuops_sim.port import ManualPersonTarget, ObstacleTarget

DT_S = 0.1
CLICKED_POINT_MM = (2000.0, 3000.0)
CART_PATH_MM = ((1000.0, 1000.0), (6000.0, 1000.0))


class QueuedButtons:
    """Stands in for PlacementButtons: hands out the placements given to it once."""

    def __init__(self, *placements: Placement) -> None:
        self._placements = placements
        self._is_removal_requested = False
        self.speed_changes: tuple[WalkingSpeedChange, ...] = ()
        self.shown_speeds_mm_s: list[float] = []

    def take_walking_speed_changes(self) -> tuple[WalkingSpeedChange, ...]:
        changes, self.speed_changes = self.speed_changes, ()
        return changes

    def show_walking_speed(self, speed_mm_s: float) -> None:
        self.shown_speeds_mm_s.append(speed_mm_s)

    def press_remove_all(self, *later_placements: Placement) -> None:
        self._is_removal_requested = True
        self._placements = later_placements

    def take_removal_request(self) -> bool:
        is_requested, self._is_removal_requested = self._is_removal_requested, False
        return is_requested

    def take_placements(self) -> tuple[Placement, ...]:
        placements, self._placements = self._placements, ()
        return placements


class RecordingTarget(ObstacleTarget):
    def __init__(self, *existing: ObstaclePlan) -> None:
        self.plans: dict[str, ObstaclePlan] = {_id_of(plan): plan for plan in existing}

    def add(self, plan: ObstaclePlan) -> None:
        if _id_of(plan) in self.plans:
            raise DuplicateObstacleError(_id_of(plan))
        self.plans[_id_of(plan)] = plan

    def plan_of(self, obstacle_id: str) -> ObstaclePlan | None:
        return self.plans.get(obstacle_id)

    def remove(self, obstacle_id: str) -> None:
        del self.plans[obstacle_id]


class SpeedTarget(ManualPersonTarget):
    """Walks 100 mm/s faster or slower for each change."""

    speed_mm_s = 400.0

    def walking_speed_mm_s(self) -> float:
        return self.speed_mm_s

    def change_walking_speed(self, change: WalkingSpeedChange) -> None:
        self.speed_mm_s += 100.0 if change is WalkingSpeedChange.FASTER else -100.0


class ManualPersonSlot(SpeedTarget):
    """Stands in for the obstacle set: holds one key-walked person, or refuses."""

    def __init__(self, refusal: ManualPlacementOutcome | DuplicateObstacleError | None = None):
        self._refusal = refusal
        self.plans: list[PersonPlan] = []

    def place_manual_person(self, plan: PersonPlan) -> ManualPlacementOutcome:
        if isinstance(self._refusal, DuplicateObstacleError):
            raise self._refusal
        if self._refusal is not None:
            return self._refusal
        if self.plans:
            return ManualPlacementOutcome.ALREADY_PLACED
        self.plans.append(plan)
        return ManualPlacementOutcome.PLACED


class World(RecordingTarget, SpeedTarget):
    """Both targets in one, as the obstacle set is: the walked person has a plan there too."""

    def place_manual_person(self, plan: PersonPlan) -> ManualPlacementOutcome:
        self.add(plan)
        return ManualPlacementOutcome.PLACED


def _id_of(plan: ObstaclePlan) -> str:
    return plan.person_id if isinstance(plan, PersonPlan) else plan.obstacle_id


def _placed(*placements: Placement, target: RecordingTarget | None = None) -> RecordingTarget:
    target = target or RecordingTarget()
    ClickedObstaclePlacer(QueuedButtons(*placements), target, ManualPersonSlot()).step(DT_S)
    return target


def test_box_stands_at_the_clicked_point() -> None:
    target = _placed(Placement(PlacementKind.BOX, (CLICKED_POINT_MM,)))

    assert target.plans == {
        "box-clicked-1": BoxPlacement("box-clicked-1", Pose(2000.0, 3000.0, 0.0), CLICKED_BOX_SHAPE)
    }


def test_person_starts_at_the_clicked_point_and_wanders() -> None:
    target = _placed(Placement(PlacementKind.PERSON, (CLICKED_POINT_MM,)))

    (plan,) = target.plans.values()
    assert plan == PersonPlan("person-clicked-1", 2000.0, 3000.0)
    assert plan.goal_mm is None


def test_cart_drives_back_and_forth_between_the_clicked_points() -> None:
    target = _placed(Placement(PlacementKind.CART, CART_PATH_MM))

    assert target.plans == {
        "cart-clicked-1": CartPlan(
            "cart-clicked-1",
            CART_PATH_MM,
            CLICKED_CART_SPEED_MM_S,
            CLICKED_CART_SHAPE,
            CartPathEnd.LOOP,
        )
    }


def test_each_placement_gets_a_new_id() -> None:
    box = Placement(PlacementKind.BOX, (CLICKED_POINT_MM,))

    target = _placed(box, box, Placement(PlacementKind.PERSON, (CLICKED_POINT_MM,)))

    assert set(target.plans) == {"box-clicked-1", "box-clicked-2", "person-clicked-3"}


def test_ids_in_use_are_skipped() -> None:
    # A scenario or the control API can use the same id form. A clash would end the tick.
    existing = BoxPlacement("box-clicked-1", Pose(0.0, 0.0, 0.0), CLICKED_BOX_SHAPE)

    target = _placed(
        Placement(PlacementKind.BOX, (CLICKED_POINT_MM,)), target=RecordingTarget(existing)
    )

    assert set(target.plans) == {"box-clicked-1", "box-clicked-2"}
    assert target.plans["box-clicked-1"] is existing


@pytest.mark.parametrize("kind", list(PlacementKind))
def test_every_kind_gives_a_valid_plan(kind: PlacementKind) -> None:
    world = World()
    buttons = QueuedButtons(Placement(kind, CART_PATH_MM[: kind.point_count]))

    ClickedObstaclePlacer(buttons, world, world).step(DT_S)

    assert len(world.plans) == 1


def test_walked_person_goes_to_the_manual_person_target() -> None:
    target = RecordingTarget()
    slot = ManualPersonSlot()
    buttons = QueuedButtons(Placement(PlacementKind.WALKED_PERSON, (CLICKED_POINT_MM,)))

    ClickedObstaclePlacer(buttons, target, slot).step(DT_S)

    assert slot.plans == [PersonPlan("walked-person-clicked-1", *CLICKED_POINT_MM)]
    # The obstacle target would hand the person to the wandering people.
    assert target.plans == {}


def test_only_the_walked_person_goes_to_the_manual_person_target() -> None:
    # The two person buttons are separate: people can wander around the walked person.
    target = RecordingTarget()
    slot = ManualPersonSlot()
    person = Placement(PlacementKind.PERSON, (CLICKED_POINT_MM,))
    buttons = QueuedButtons(
        Placement(PlacementKind.WALKED_PERSON, (CLICKED_POINT_MM,)),
        person,
        person,
        Placement(PlacementKind.BOX, (CLICKED_POINT_MM,)),
        Placement(PlacementKind.CART, CART_PATH_MM),
    )

    ClickedObstaclePlacer(buttons, target, slot).step(DT_S)

    assert list(target.plans) == [
        "person-clicked-2",
        "person-clicked-3",
        "box-clicked-4",
        "cart-clicked-5",
    ]
    assert len(slot.plans) == 1


def test_second_walked_person_is_refused_with_a_warning(caplog) -> None:
    slot = ManualPersonSlot()
    buttons = QueuedButtons(
        Placement(PlacementKind.WALKED_PERSON, (CLICKED_POINT_MM,)),
        Placement(PlacementKind.WALKED_PERSON, ((7000.0, 7000.0),)),
    )

    with caplog.at_level(logging.WARNING):
        ClickedObstaclePlacer(buttons, RecordingTarget(), slot).step(DT_S)

    assert slot.plans == [PersonPlan("walked-person-clicked-1", *CLICKED_POINT_MM)]
    assert "remove the placed person first" in caplog.text


@pytest.mark.parametrize(
    ("refusal", "warning"),
    [
        (ManualPlacementOutcome.BLOCKED, "no room for the body at (2000, 3000) mm"),
        (DuplicateObstacleError("walked-person-clicked-1-leg-1"), "a leg id is in use"),
    ],
)
def test_a_click_that_cannot_place_the_person_does_not_end_the_run(
    caplog, refusal, warning
) -> None:
    # The placer runs in the tick loop. An error raised here would stop the simulator.
    target = RecordingTarget()
    buttons = QueuedButtons(
        Placement(PlacementKind.WALKED_PERSON, (CLICKED_POINT_MM,)),
        Placement(PlacementKind.BOX, (CLICKED_POINT_MM,)),
    )

    with caplog.at_level(logging.WARNING):
        ClickedObstaclePlacer(buttons, target, ManualPersonSlot(refusal)).step(DT_S)

    assert warning in caplog.text
    # The placement after the refused one is still done.
    assert list(target.plans) == ["box-clicked-2"]


def test_remove_all_takes_out_every_clicked_obstacle_and_no_other() -> None:
    # A box of the scenario or the control API is part of the test setup, not a click.
    existing = BoxPlacement("box-1", Pose(0.0, 0.0, 0.0), CLICKED_BOX_SHAPE)
    target = World(existing)
    buttons = QueuedButtons(
        *(Placement(kind, CART_PATH_MM[: kind.point_count]) for kind in PlacementKind)
    )
    placer = ClickedObstaclePlacer(buttons, target, target)
    placer.step(DT_S)
    assert len(target.plans) == 1 + len(PlacementKind)

    buttons.press_remove_all()
    placer.step(DT_S)

    assert target.plans == {"box-1": existing}


def test_placement_after_remove_all_in_the_same_tick_stays() -> None:
    target = World()
    box = Placement(PlacementKind.BOX, (CLICKED_POINT_MM,))
    buttons = QueuedButtons(box)
    placer = ClickedObstaclePlacer(buttons, target, target)
    placer.step(DT_S)

    buttons.press_remove_all(box)
    placer.step(DT_S)

    assert list(target.plans) == ["box-clicked-2"]


def test_remove_all_skips_an_obstacle_that_is_already_gone() -> None:
    # The control API can remove a clicked obstacle first. An unknown id would end the tick.
    target = World()
    box = Placement(PlacementKind.BOX, (CLICKED_POINT_MM,))
    buttons = QueuedButtons(box, box)
    placer = ClickedObstaclePlacer(buttons, target, target)
    placer.step(DT_S)
    target.remove("box-clicked-1")

    buttons.press_remove_all()
    placer.step(DT_S)

    assert target.plans == {}


def test_remove_all_keeps_an_obstacle_that_took_over_a_clicked_id() -> None:
    target = World()
    buttons = QueuedButtons(Placement(PlacementKind.BOX, (CLICKED_POINT_MM,)))
    placer = ClickedObstaclePlacer(buttons, target, target)
    placer.step(DT_S)
    target.remove("box-clicked-1")
    successor = BoxPlacement("box-clicked-1", Pose(0.0, 0.0, 0.0), CLICKED_BOX_SHAPE)
    target.add(successor)

    buttons.press_remove_all()
    placer.step(DT_S)

    assert target.plans == {"box-clicked-1": successor}


def test_window_shows_the_speed_from_the_start_and_after_each_change() -> None:
    buttons = QueuedButtons()
    placer = ClickedObstaclePlacer(buttons, RecordingTarget(), ManualPersonSlot())
    assert buttons.shown_speeds_mm_s == [400.0]

    buttons.speed_changes = (WalkingSpeedChange.FASTER, WalkingSpeedChange.FASTER)
    placer.step(DT_S)
    placer.step(DT_S)

    assert buttons.shown_speeds_mm_s[-1] == 600.0
