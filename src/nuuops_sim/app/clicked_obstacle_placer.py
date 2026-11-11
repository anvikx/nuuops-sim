from typing import assert_never

from nuuops_sim.engine import Placement, PlacementButtons, PlacementKind
from nuuops_sim.model import (
    BoxPlacement,
    CartPathEnd,
    CartPlan,
    ObstaclePlan,
    PersonPlan,
    Pose,
    RectangleShape,
)
from nuuops_sim.port import ObstacleTarget

# The box of scenarios/reroute-around-box.yaml, which the planner drives around.
CLICKED_BOX_SHAPE = RectangleShape(600.0, 600.0)
CLICKED_BOX_HEADING_DEG = 0.0
# The cart of scenarios/obstacles-block-path.yaml.
CLICKED_CART_SHAPE = RectangleShape(600.0, 400.0)
CLICKED_CART_SPEED_MM_S = 300.0
CLICKED_ID_PART = "clicked"


class ClickedObstaclePlacer:
    """Puts the obstacles placed with the mouse in the sim window into the world.

    Clicks arrive while the window draws, in the engine step. The placer runs after the
    sensors, so the obstacles stay the same for the whole tick, and the next tick has them.

    A clicked person has no goal, so it wanders. A clicked cart drives from its first point to
    its second and back, again and again.
    """

    def __init__(self, buttons: PlacementButtons, obstacles: ObstacleTarget) -> None:
        self._buttons = buttons
        self._obstacles = obstacles
        self._placed_count = 0

    def step(self, _dt_s: float) -> None:
        for placement in self._buttons.take_placements():
            self._obstacles.add(self._plan(placement))

    def _plan(self, placement: Placement) -> ObstaclePlan:
        obstacle_id = self._next_id(placement.kind)
        points_mm = placement.points_mm
        match placement.kind:
            case PlacementKind.BOX:
                (x_mm, y_mm), *_ = points_mm
                return BoxPlacement(
                    obstacle_id, Pose(x_mm, y_mm, CLICKED_BOX_HEADING_DEG), CLICKED_BOX_SHAPE
                )
            case PlacementKind.PERSON:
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
