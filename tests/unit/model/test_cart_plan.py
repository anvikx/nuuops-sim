import pytest

from nuuops_sim.model import CartPlan, RectangleShape

CART = RectangleShape(1200.0, 600.0)


def test_path_length_sums_the_legs():
    plan = CartPlan("cart_1", ((0.0, 0.0), (3000.0, 0.0), (3000.0, 4000.0)), 500.0, CART)

    assert plan.path_length_mm() == 7000.0


@pytest.mark.parametrize(
    ("path_mm", "speed_mm_s", "message"),
    [
        (((0.0, 0.0),), 500.0, "at least 2 points"),
        (((0.0, 0.0), (1.0, 0.0)), 0.0, "speed_mm_s"),
        (((5.0, 5.0), (5.0, 5.0)), 500.0, "same point"),
    ],
)
def test_plan_that_cannot_drive_is_rejected(path_mm, speed_mm_s, message):
    with pytest.raises(ValueError, match=message):
        CartPlan("cart_1", path_mm, speed_mm_s, CART)
