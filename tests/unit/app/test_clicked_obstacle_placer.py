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
    ObstaclePlan,
    PersonPlan,
    Pose,
)
from nuuops_sim.port import ObstacleTarget

DT_S = 0.1
CLICKED_POINT_MM = (2000.0, 3000.0)
CART_PATH_MM = ((1000.0, 1000.0), (6000.0, 1000.0))


class QueuedButtons:
    """Stands in for PlacementButtons: hands out the placements given to it once."""

    def __init__(self, *placements: Placement) -> None:
        self._placements = placements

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


def _id_of(plan: ObstaclePlan) -> str:
    return plan.person_id if isinstance(plan, PersonPlan) else plan.obstacle_id


def _placed(*placements: Placement, target: RecordingTarget | None = None) -> RecordingTarget:
    target = target or RecordingTarget()
    ClickedObstaclePlacer(QueuedButtons(*placements), target).step(DT_S)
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
    points_mm = CART_PATH_MM[: kind.point_count]

    target = _placed(Placement(kind, points_mm))

    assert len(target.plans) == 1
