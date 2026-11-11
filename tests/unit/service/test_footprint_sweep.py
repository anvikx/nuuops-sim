import numpy as np
import pytest

from nuuops_sim.model import RobotBodySpec, Twist
from nuuops_sim.service import FootprintSweep, SpeedRamp

# Half length 350, half width 250.
BODY = RobotBodySpec(700.0, 500.0, 1000.0, 200.0, 120.0, 250.0, 270.0, 300.0, 150.0, 1300.0, ())
SLOW_SPEED_MM_S = 300.0
FAST_SPEED_MM_S = 800.0
SIDE_CLEARANCE = SpeedRamp(50.0, 75.0, SLOW_SPEED_MM_S, FAST_SPEED_MM_S)
SWEEP = FootprintSweep(BODY, SIDE_CLEARANCE)
STRAIGHT = Twist(SLOW_SPEED_MM_S, 0.0)
ARC_MM = 600.0


def hits(*points_mm: tuple[float, float]) -> np.ndarray:
    return np.array(points_mm, dtype=np.float64).reshape(-1, 2)


def test_no_hits_is_clear() -> None:
    assert SWEEP.is_clear(hits(), STRAIGHT, ARC_MM)


def test_hit_the_side_passes_inside_the_clearance_is_not_clear() -> None:
    # The global plan keeps 250 mm from a point: the side passes it 30 mm off, inside 50 mm.
    assert not SWEEP.is_clear(hits((600.0, 280.0)), STRAIGHT, ARC_MM)


def test_hit_the_side_passes_outside_the_clearance_is_clear() -> None:
    assert SWEEP.is_clear(hits((600.0, 320.0)), STRAIGHT, ARC_MM)


def test_turning_away_clears_a_hit_the_straight_arc_passes_too_close() -> None:
    turning_right = Twist(SLOW_SPEED_MM_S, -20.0)

    assert SWEEP.is_clear(hits((600.0, 280.0)), turning_right, ARC_MM)


def test_hit_past_the_arc_end_does_not_count() -> None:
    # The robot stops at the path end, so a hit beyond it is not in the sweep.
    assert SWEEP.is_clear(hits((1500.0, 0.0)), STRAIGHT, ARC_MM)


def test_robot_already_near_a_hit_may_drive_away_from_it() -> None:
    # Without this a robot that starts 20 mm from a wall could never move.
    assert SWEEP.is_clear(hits((0.0, 270.0)), STRAIGHT, ARC_MM)


def test_robot_already_near_a_hit_may_not_drive_closer() -> None:
    turning_left = Twist(SLOW_SPEED_MM_S, 30.0)

    assert not SWEEP.is_clear(hits((200.0, 270.0)), turning_left, ARC_MM)


# 65 mm off the side: inside 75 mm at fast speed, outside 50 mm at slow speed.
HIT_65_MM_OFF_THE_SIDE = (600.0, 315.0)


def test_hit_outside_the_slow_side_clearance_is_clear_at_slow_speed() -> None:
    assert SWEEP.is_clear(hits(HIT_65_MM_OFF_THE_SIDE), STRAIGHT, ARC_MM)


def test_side_clearance_grows_with_speed() -> None:
    fast = Twist(FAST_SPEED_MM_S, 0.0)

    assert not SWEEP.is_clear(hits(HIT_65_MM_OFF_THE_SIDE), fast, ARC_MM)


def test_standing_twist_is_rejected() -> None:
    with pytest.raises(ValueError, match="linear_mm_s"):
        SWEEP.is_clear(hits((600.0, 280.0)), Twist(0.0, 30.0), ARC_MM)


def test_turn_in_place_that_swings_a_corner_into_a_hit_is_not_clear() -> None:
    # The front left corner (350, 250) sweeps a 430 mm circle. A hit on it, ahead and left.
    assert not SWEEP.is_turn_clear(hits((0.0, 420.0)), 90.0)


def test_turn_in_place_clear_of_the_corner_circle_is_clear() -> None:
    assert SWEEP.is_turn_clear(hits((0.0, 500.0)), 90.0)


def test_turn_in_place_stops_short_of_a_hit_past_the_turn() -> None:
    # The corner reaches the hit only after 90 degrees. A 30 degree turn does not.
    assert SWEEP.is_turn_clear(hits((0.0, 420.0)), 30.0)


def test_turn_away_from_a_near_hit_is_clear() -> None:
    # The front left corner moves away from a hit just past it when the robot turns right.
    assert SWEEP.is_turn_clear(hits((360.0, 260.0)), -30.0)
