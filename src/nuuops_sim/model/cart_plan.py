import math
from dataclasses import dataclass
from itertools import pairwise

from nuuops_sim.model.cart_path_end import CartPathEnd
from nuuops_sim.model.rectangle_shape import RectangleShape

MIN_PATH_POINT_COUNT = 2


@dataclass(frozen=True, slots=True)
class CartPlan:
    """A cart that drives its path at a fixed speed and gives way to nothing."""

    obstacle_id: str
    path_mm: tuple[tuple[float, float], ...]
    speed_mm_s: float
    shape: RectangleShape
    path_end: CartPathEnd = CartPathEnd.STOP

    def __post_init__(self) -> None:
        if len(self.path_mm) < MIN_PATH_POINT_COUNT:
            msg = f"path_mm needs at least {MIN_PATH_POINT_COUNT} points, got {len(self.path_mm)}"
            raise ValueError(msg)
        if self.speed_mm_s <= 0:
            msg = f"speed_mm_s must be positive, got {self.speed_mm_s}"
            raise ValueError(msg)
        if self.path_length_mm() == 0:
            msg = "path_mm points are all the same point, the cart has nowhere to go"
            raise ValueError(msg)

    def path_length_mm(self) -> float:
        return sum(math.dist(start, end) for start, end in pairwise(self.path_mm))
