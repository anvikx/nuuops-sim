import pytest

from nuuops_sim.model import CartPathEnd, CartPlan, RectangleShape
from nuuops_sim.service import CartMotion

SHAPE = RectangleShape(1200.0, 600.0)
# 3 m east, then 4 m north.
L_PATH = ((0.0, 0.0), (3000.0, 0.0), (3000.0, 4000.0))
SPEED_MM_S = 1000.0


def drive(path_end: CartPathEnd, seconds: float, path=L_PATH) -> tuple[float, float, float]:
    cart = CartMotion(CartPlan("cart_1", path, SPEED_MM_S, SHAPE, path_end))
    cart.step(seconds)
    pose = cart.obstacle_pose()
    return (round(pose.x_mm, 6), round(pose.y_mm, 6), round(pose.heading_deg, 6))


def test_cart_starts_at_the_first_point_facing_the_first_leg():
    assert drive(CartPathEnd.STOP, 0.0) == (0.0, 0.0, 0.0)


@pytest.mark.parametrize(
    ("seconds", "expected"),
    [
        (1.5, (1500.0, 0.0, 0.0)),
        # On the corner the cart already faces the next leg.
        (3.0, (3000.0, 0.0, 90.0)),
        (5.0, (3000.0, 2000.0, 90.0)),
    ],
)
def test_cart_drives_along_the_path_at_its_speed(seconds, expected):
    assert drive(CartPathEnd.STOP, seconds) == expected


def test_stop_holds_the_cart_at_the_last_point():
    assert drive(CartPathEnd.STOP, 60.0) == (3000.0, 4000.0, 90.0)


def test_loop_drives_back_to_the_first_point_and_starts_again():
    # The closing leg runs 5 m from (3000, 4000) back to (0, 0), so one lap is 12 m.
    assert drive(CartPathEnd.LOOP, 9.5) == (1500.0, 2000.0, -126.869898)
    assert drive(CartPathEnd.LOOP, 12.0 + 1.5) == (1500.0, 0.0, 0.0)


def test_repeated_points_do_not_make_a_leg_without_heading():
    # A back and forth route written as A, B, A. The closing leg A to A has no length.
    there_and_back = ((0.0, 0.0), (2000.0, 0.0), (2000.0, 0.0), (0.0, 0.0))

    assert drive(CartPathEnd.LOOP, 3.0, there_and_back) == (1000.0, 0.0, 180.0)
    assert drive(CartPathEnd.LOOP, 4.0, there_and_back) == (0.0, 0.0, 0.0)
