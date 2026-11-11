from typing import Literal, Self

from pydantic import BaseModel, Field, model_validator

from nuuops_sim.config.point_spec import PointSpec
from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG
from nuuops_sim.model.cart_path_end import CartPathEnd
from nuuops_sim.model.cart_plan import MIN_PATH_POINT_COUNT, CartPlan
from nuuops_sim.model.rectangle_shape import RectangleShape


class CartObstacle(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["cart"]
    id: str = Field(min_length=1)
    path: tuple[PointSpec, ...] = Field(min_length=MIN_PATH_POINT_COUNT)
    speed_mm_s: float = Field(gt=0)
    # length_mm lies along the direction of travel.
    length_mm: float = Field(gt=0)
    width_mm: float = Field(gt=0)
    path_end: CartPathEnd = CartPathEnd.STOP

    @model_validator(mode="after")
    def _check_plan(self) -> Self:
        # CartPlan also rejects a path whose points are all the same. Build it here so
        # that a bad body fails validation, not the tick that adds the cart.
        self.to_plan()
        return self

    def to_plan(self) -> CartPlan:
        return CartPlan(
            obstacle_id=self.id,
            path_mm=tuple((point.x_mm, point.y_mm) for point in self.path),
            speed_mm_s=self.speed_mm_s,
            shape=RectangleShape(self.length_mm, self.width_mm),
            path_end=self.path_end,
        )
