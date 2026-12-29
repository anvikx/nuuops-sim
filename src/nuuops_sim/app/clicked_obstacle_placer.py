import logging
from typing import assert_never

from nuuops_sim.engine import Placement, PlacementButtons, PlacementKind
from nuuops_sim.model import (
    BoxPlacement,
    CartPathEnd,
    CartPlan,
    DuplicateObstacleError,
    ManualPlacementOutcome,
    ObstaclePlan,
    PersonPlan,
    Pose,
    RectangleShape,
)
from nuuops_sim.port import ManualPersonTarget, ObstacleTarget

# The box of scenarios/reroute-around-box.yaml, which the planner drives around.
CLICKED_BOX_SHAPE = RectangleShape(600.0, 600.0)
CLICKED_BOX_HEADING_DEG = 0.0
# The cart of scenarios/obstacles-block-path.yaml.
CLICKED_CART_SHAPE = RectangleShape(600.0, 400.0)
CLICKED_CART_SPEED_MM_S = 300.0
CLICKED_ID_PART = "clicked"

_LOG = logging.getLogger(__name__)


class ClickedObstaclePlacer:
    """Puts the obstacles placed with the mouse in the sim window into the world.

    Clicks arrive while the window draws, in the engine step. The placer runs after the
    sensors, so the obstacles stay the same for the whole tick, and the next tick has them.

    A clicked person has no goal, so it wanders. A clicked cart drives from its first point to
    its second and back, again and again.

    The walked person is the one person that the arrow keys walk. It stands where it was
    clicked, and a click that cannot place it only logs a warning.

    The remove button takes out only what this placer put in. Obstacles of the scenario and
    of the control API stay.

    The speed buttons change the speed of the walked person, and the window shows the result.
    """

    def __init__(
        self,
        buttons: PlacementButtons,
        obstacles: ObstacleTarget,
        manual_person: ManualPersonTarget,
    ) -> None:
        self._buttons = buttons
        self._obstacles = obstacles
        self._manual_person = manual_person
        self._placed_count = 0
        self._placed_plans: dict[str, ObstaclePlan] = {}
        buttons.show_walking_speed(manual_person.walking_speed_mm_s())

    def step(self, _dt_s: float) -> None:
        if self._buttons.take_removal_request():
            self._remove_placed()
        for placement in self._buttons.take_placements():
            plan = self._plan(placement)
            if placement.kind is PlacementKind.WALKED_PERSON and isinstance(plan, PersonPlan):
                self._place_manual_person(plan)
                continue
            self._obstacles.add(plan)
            self._placed_plans[_id_of(plan)] = plan
        for change in self._buttons.take_walking_speed_changes():
            self._manual_person.change_walking_speed(change)
            self._buttons.show_walking_speed(self._manual_person.walking_speed_mm_s())

    def _remove_placed(self) -> None:
        for obstacle_id, plan in self._placed_plans.items():
            # The control API can remove a clicked obstacle and give its id to another one.
            if self._obstacles.plan_of(obstacle_id) == plan:
                self._obstacles.remove(obstacle_id)
        self._placed_plans.clear()

    def _place_manual_person(self, plan: PersonPlan) -> None:
        try:
            outcome = self._manual_person.place_manual_person(plan)
        except DuplicateObstacleError:
            # The id of the body is new, but a leg id made from it is in use. A wrong click
            # must not end the run.
            _LOG.warning("clicked person %s not placed: a leg id is in use", plan.person_id)
            return
        match outcome:
            case ManualPlacementOutcome.PLACED:
                self._placed_plans[plan.person_id] = plan
            case ManualPlacementOutcome.ALREADY_PLACED:
                _LOG.warning("clicked person not placed: remove the placed person first")
            case ManualPlacementOutcome.BLOCKED:
                _LOG.warning(
                    "clicked person not placed: no room for the body at (%.0f, %.0f) mm",
                    plan.start_x_mm,
                    plan.start_y_mm,
                )
            case _:
                assert_never(outcome)

    def _plan(self, placement: Placement) -> ObstaclePlan:
        obstacle_id = self._next_id(placement.kind)
        points_mm = placement.points_mm
        match placement.kind:
            case PlacementKind.BOX:
                (x_mm, y_mm), *_ = points_mm
                return BoxPlacement(
                    obstacle_id, Pose(x_mm, y_mm, CLICKED_BOX_HEADING_DEG), CLICKED_BOX_SHAPE
                )
            case PlacementKind.PERSON | PlacementKind.WALKED_PERSON:
                (x_mm, y_mm), *_ = points_mm
                return PersonPlan(obstacle_id, x_mm, y_mm)
            case PlacementKind.CART:
                # LOOP drives from the last point back to the first one.
                return CartPlan(
                    obstacle_id,
                    points_mm,
                    CLICKED_CART_SPEED_MM_S,
                    CLICKED_CART_SHAPE,
                    CartPathEnd.LOOP,
                )
            case _:
                assert_never(placement.kind)

    def _next_id(self, kind: PlacementKind) -> str:
        # The scenario or the control API can use an id of this form, so skip the ids in use.
        while True:
            self._placed_count += 1
            obstacle_id = f"{kind}-{CLICKED_ID_PART}-{self._placed_count}"
            if self._obstacles.plan_of(obstacle_id) is None:
                return obstacle_id


def _id_of(plan: ObstaclePlan) -> str:
    return plan.person_id if isinstance(plan, PersonPlan) else plan.obstacle_id
