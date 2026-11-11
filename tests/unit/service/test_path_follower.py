import numpy as np
import pytest

from nuuops_sim.model import LaserScan, LaserSpec, LocalizationEstimate, Pose, RobotBodySpec
from nuuops_sim.port import SensorPort
from nuuops_sim.service import PathFollower, PlannedPath, StoppingDistanceModel

LASER_NAME = "front"
MAX_RANGE_MM = 10000.0
FRONT_CLEARANCE_MM = 100.0
PADDING_SLOW_MM = 50.0
PADDING_FAST_MM = 100.0
SLOW_SPEED_MM_S = 300.0
FAST_SPEED_MM_S = 800.0
DECELERATION_MM_S2 = 300.0
STOPPING = StoppingDistanceModel(
    FRONT_CLEARANCE_MM,
    PADDING_SLOW_MM,
    PADDING_FAST_MM,
    SLOW_SPEED_MM_S,
    FAST_SPEED_MM_S,
    DECELERATION_MM_S2,
)
HALF_LENGTH_MM = 350.0
BEAM_ANGLES_DEG = np.linspace(-90.0, 90.0, 181)
LASER = LaserSpec(LASER_NAME, 0.0, 0.0, 0.0, 180.0, 181, MAX_RANGE_MM, 10.0)
BODY = RobotBodySpec(
    700.0, 500.0, 1000.0, 200.0, 120.0, 250.0, 270.0, 300.0, 150.0, 1300.0, (LASER,)
)
STRAIGHT_PATH = PlannedPath(((0.0, 0.0), (10000.0, 0.0)), 10000.0)
FAR_AWAY_POSE = Pose(0.0, 0.0, 0.0)


class ScriptedSensorPort(SensorPort):
    """Returns the scan set by the test; raises RuntimeError before any scan, like LaserSensor."""

    def __init__(self) -> None:
        self.scan: LaserScan | None = None

    def latest_scan(self, laser_name: str) -> LaserScan:
        if self.scan is None:
            msg = f"laser {laser_name} has no scan yet"
            raise RuntimeError(msg)
        return self.scan

    def localization(self) -> LocalizationEstimate:
        raise NotImplementedError

    def detections(self):
        raise NotImplementedError


def scan_with_wall(x_mm, half_extent_mm=MAX_RANGE_MM):
    """Flat wall at x_mm ahead, seen by every beam whose hit is within half_extent_mm sideways."""
    ranges_mm = np.full(BEAM_ANGLES_DEG.shape, MAX_RANGE_MM)
    angles_rad = np.radians(BEAM_ANGLES_DEG)
    on_wall = (np.cos(angles_rad) > 0) & (np.abs(x_mm * np.tan(angles_rad)) <= half_extent_mm)
    ranges_mm[on_wall] = x_mm / np.cos(angles_rad[on_wall])
    return LaserScan(LASER_NAME, 0, BEAM_ANGLES_DEG, ranges_mm)


def clear_scan():
    return LaserScan(LASER_NAME, 0, BEAM_ANGLES_DEG, np.full(BEAM_ANGLES_DEG.shape, MAX_RANGE_MM))


def scan_with_post(x_mm, y_mm):
    """One hit at (x_mm, y_mm) in the robot frame, everything else clear."""
    ranges_mm = np.full(BEAM_ANGLES_DEG.shape, MAX_RANGE_MM)
    angle_deg = np.degrees(np.arctan2(y_mm, x_mm))
    index = int(np.argmin(np.abs(BEAM_ANGLES_DEG - angle_deg)))
    ranges_mm[index] = np.hypot(x_mm, y_mm)
    return LaserScan(LASER_NAME, 0, BEAM_ANGLES_DEG, ranges_mm)


def make_follower(scan):
    sensors = ScriptedSensorPort()
    sensors.scan = scan
    return PathFollower(BODY, sensors, (LASER_NAME,), STOPPING)


def test_free_corridor_drives_forward_at_max_speed():
    twist = make_follower(clear_scan()).twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE)
    assert twist.linear_mm_s == pytest.approx(BODY.max_linear_velocity_mm_s)
    assert twist.angular_deg_s == pytest.approx(0.0)


def test_obstacle_inside_stopping_distance_gives_zero_speed():
    wall_x_mm = HALF_LENGTH_MM + STOPPING.stopping_distance_mm(0.0) - 1.0
    twist = make_follower(scan_with_wall(wall_x_mm)).twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE)
    assert twist.linear_mm_s == 0.0


def test_farther_obstacle_slows_but_does_not_stop():
    wall_x_mm = HALF_LENGTH_MM + 400.0
    twist = make_follower(scan_with_wall(wall_x_mm)).twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE)
    assert 0.0 < twist.linear_mm_s < BODY.max_linear_velocity_mm_s


def test_speed_still_stops_within_gap_before_clearance():
    gap_mm = 400.0
    wall_x_mm = HALF_LENGTH_MM + gap_mm
    twist = make_follower(scan_with_wall(wall_x_mm)).twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE)
    stopping_mm = STOPPING.stopping_distance_mm(twist.linear_mm_s)
    assert stopping_mm == pytest.approx(wall_x_mm - HALF_LENGTH_MM)


def test_obstacle_beside_corridor_does_not_slow_the_robot():
    beside_mm = BODY.footprint_width_mm / 2 + 100.0
    scan = scan_with_post(HALF_LENGTH_MM + 100.0, beside_mm)
    twist = make_follower(scan).twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE)
    assert twist.linear_mm_s == pytest.approx(BODY.max_linear_velocity_mm_s)


def test_obstacle_behind_the_robot_does_not_slow_it():
    scan = scan_with_post(-HALF_LENGTH_MM - 100.0, 0.0)
    twist = make_follower(scan).twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE)
    assert twist.linear_mm_s == pytest.approx(BODY.max_linear_velocity_mm_s)


@pytest.mark.parametrize(("path_y_mm", "expected_sign"), [(5000.0, 1.0), (-5000.0, -1.0)])
def test_turns_toward_the_path(path_y_mm, expected_sign):
    path = PlannedPath(((0.0, 0.0), (5000.0, path_y_mm)), 7000.0)
    twist = make_follower(clear_scan()).twist_toward(path, Pose(0.0, 0.0, 0.0))
    assert twist.angular_deg_s * expected_sign > 0.0


def test_large_heading_error_turns_in_place_even_when_blocked():
    follower = make_follower(scan_with_wall(HALF_LENGTH_MM + 10.0))
    path = PlannedPath(((0.0, 0.0), (0.0, 5000.0)), 5000.0)
    twist = follower.twist_toward(path, Pose(0.0, 0.0, 0.0))
    assert twist.linear_mm_s == 0.0
    assert twist.angular_deg_s == pytest.approx(BODY.max_angular_velocity_deg_s)


def test_no_scan_yet_gives_zero_linear_speed():
    sensors = ScriptedSensorPort()
    follower = PathFollower(BODY, sensors, (LASER_NAME,), STOPPING)
    twist = follower.twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE)
    assert twist.linear_mm_s == 0.0


def test_obstacle_inside_stopping_distance_blocks_the_path():
    wall_x_mm = HALF_LENGTH_MM + STOPPING.stopping_distance_mm(0.0) - 1.0
    follower = make_follower(scan_with_wall(wall_x_mm))
    assert follower.is_blocked(STRAIGHT_PATH, FAR_AWAY_POSE)


def test_obstacle_farther_than_stopping_distance_does_not_block():
    follower = make_follower(scan_with_wall(HALF_LENGTH_MM + 400.0))
    assert not follower.is_blocked(STRAIGHT_PATH, FAR_AWAY_POSE)


def test_wall_ahead_does_not_block_a_path_to_the_side():
    # The robot turns toward the path first. Only the strip toward the path counts.
    follower = make_follower(scan_with_wall(HALF_LENGTH_MM + 10.0))
    path = PlannedPath(((0.0, 0.0), (0.0, 5000.0)), 5000.0)
    assert not follower.is_blocked(path, Pose(0.0, 0.0, 0.0))


def test_no_scan_yet_does_not_block():
    # Nothing is known, so a replan around laser hits has nothing to plan around.
    follower = PathFollower(BODY, ScriptedSensorPort(), (LASER_NAME,), STOPPING)
    assert not follower.is_blocked(STRAIGHT_PATH, FAR_AWAY_POSE)


def test_unknown_laser_error_is_not_swallowed():
    class MissingLaserPort(ScriptedSensorPort):
        def latest_scan(self, laser_name):
            raise KeyError(laser_name)

    follower = PathFollower(BODY, MissingLaserPort(), (LASER_NAME,), STOPPING)
    with pytest.raises(KeyError):
        follower.twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE)


def test_slows_into_the_path_end():
    short_path = PlannedPath(((0.0, 0.0), (200.0, 0.0)), 200.0)
    twist = make_follower(clear_scan()).twist_toward(short_path, FAR_AWAY_POSE)
    assert twist.linear_mm_s == pytest.approx((2 * DECELERATION_MM_S2 * 200.0) ** 0.5)


def test_drives_back_to_an_end_it_overshot():
    # Previously the braking speed came from the arc left on the path, 0 past the end, so a
    # robot facing back to the goal only turned and stood until SecsToFail.
    short_path = PlannedPath(((0.0, 0.0), (200.0, 0.0)), 200.0)
    twist = make_follower(clear_scan()).twist_toward(short_path, Pose(300.0, 0.0, 180.0))
    assert twist.linear_mm_s == pytest.approx((2 * DECELERATION_MM_S2 * 100.0) ** 0.5)


@pytest.mark.parametrize("heading_deg", [-170.0, -60.0, -10.0, 0.0, 20.0, 90.0, 179.0])
def test_speeds_never_exceed_body_limits(heading_deg):
    path = PlannedPath(((0.0, 0.0), (3000.0, 4000.0), (9000.0, 4000.0)), 11000.0)
    twist = make_follower(clear_scan()).twist_toward(path, Pose(0.0, 0.0, heading_deg))
    assert 0.0 <= twist.linear_mm_s <= BODY.max_linear_velocity_mm_s
    assert abs(twist.angular_deg_s) <= BODY.max_angular_velocity_deg_s


def test_unknown_laser_name_is_rejected_at_construction():
    with pytest.raises(ValueError, match="rear"):
        PathFollower(BODY, ScriptedSensorPort(), ("rear",), STOPPING)


def test_non_positive_lookahead_is_rejected():
    with pytest.raises(ValueError, match="lookahead_distance_mm"):
        PathFollower(BODY, ScriptedSensorPort(), (LASER_NAME,), STOPPING, lookahead_distance_mm=0.0)
