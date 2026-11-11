import numpy as np

from nuuops_sim.model import BoxPlacement, ObstaclePose, Pose, RectangleShape

BOX = BoxPlacement("box_1", Pose(1000.0, 500.0, 0.0), RectangleShape(400.0, 200.0))


def test_obstacle_pose_carries_the_box_shape_and_heading():
    assert BOX.obstacle_pose() == ObstaclePose("box_1", 1000.0, 500.0, 0.0, BOX.shape)


def test_side_segments_close_around_the_box():
    sides = BOX.side_segments_mm()

    assert sides.shape == (4, 4)
    # Each side starts where the one before it ends, so people meet no gap at a corner.
    assert np.array_equal(sides[:, :2], np.roll(sides[:, 2:], 1, axis=0))
    assert set(map(tuple, sides[:, :2])) == {
        (1200.0, 600.0),
        (800.0, 600.0),
        (800.0, 400.0),
        (1200.0, 400.0),
    }
