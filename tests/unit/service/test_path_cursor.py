import pytest

from nuuops_sim.service import PathCursor, PlannedPath

L_PATH = PlannedPath(((0.0, 0.0), (1000.0, 0.0), (1000.0, 1000.0)), 2000.0)


def test_remaining_shrinks_along_the_path():
    cursor = PathCursor(L_PATH)
    assert cursor.remaining_mm(0.0, 0.0) == pytest.approx(2000.0)
    assert cursor.remaining_mm(1000.0, 400.0) == pytest.approx(600.0)


def test_point_ahead_turns_the_corner():
    assert PathCursor(L_PATH).point_ahead_mm(800.0, 0.0, 400.0) == pytest.approx((1000.0, 200.0))


def test_point_ahead_is_clamped_to_the_end():
    assert PathCursor(L_PATH).point_ahead_mm(1000.0, 900.0, 5000.0) == pytest.approx(
        (1000.0, 1000.0)
    )


def test_single_waypoint_path_targets_that_point():
    cursor = PathCursor(PlannedPath(((300.0, 400.0),), 0.0))
    assert cursor.point_ahead_mm(0.0, 0.0, 100.0) == (300.0, 400.0)


def test_empty_path_is_rejected():
    with pytest.raises(ValueError, match="no waypoints"):
        PathCursor(PlannedPath((), 0.0))
