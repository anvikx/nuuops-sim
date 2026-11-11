import math

import numpy as np
import pytest

from nuuops_sim.model import LaserScan, LaserSpec, LocalizationEstimate, Pose, RobotBodySpec
from nuuops_sim.port import SensorPort
from nuuops_sim.service import (
    FootprintSweep,
    PathFollower,
    PlannedPath,
    SpeedRamp,
    StoppingDistanceModel,
)
from nuuops_sim.service.path_follower import DEFAULT_LOOKAHEAD_DISTANCE_MM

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
SIDE_CLEARANCE_MM = 50.0
SWEEP = FootprintSweep(
    BODY, SpeedRamp(SIDE_CLEARANCE_MM, SIDE_CLEARANCE_MM, SLOW_SPEED_MM_S, FAST_SPEED_MM_S)
)
STRAIGHT_PATH = PlannedPath(((0.0, 0.0), (10000.0, 0.0)), 10000.0)
FAR_AWAY_POSE = Pose(0.0, 0.0, 0.0)
STANDING_MM_S = 0.0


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


def scan_with_posts(*posts_mm):
    """One hit per (x_mm, y_mm) in the robot frame, everything else clear."""
    ranges_mm = np.full(BEAM_ANGLES_DEG.shape, MAX_RANGE_MM)
    for x_mm, y_mm in posts_mm:
        index = int(np.argmin(np.abs(BEAM_ANGLES_DEG - np.degrees(np.arctan2(y_mm, x_mm)))))
        ranges_mm[index] = np.hypot(x_mm, y_mm)
    return LaserScan(LASER_NAME, 0, BEAM_ANGLES_DEG, ranges_mm)


def scan_with_post(x_mm, y_mm):
    return scan_with_posts((x_mm, y_mm))


def make_follower(scan):
    sensors = ScriptedSensorPort()
    sensors.scan = scan
    return PathFollower(BODY, sensors, (LASER_NAME,), STOPPING, SWEEP)


def test_free_corridor_drives_forward_at_max_speed():
    twist = make_follower(clear_scan()).twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE, STANDING_MM_S)
    assert twist.linear_mm_s == pytest.approx(BODY.max_linear_velocity_mm_s)
    assert twist.angular_deg_s == pytest.approx(0.0)


def test_obstacle_inside_stopping_distance_gives_zero_speed():
    wall_x_mm = HALF_LENGTH_MM + STOPPING.stopping_distance_mm(0.0) - 1.0
    twist = make_follower(scan_with_wall(wall_x_mm)).twist_toward(
        STRAIGHT_PATH, FAR_AWAY_POSE, STANDING_MM_S
    )
    assert twist.linear_mm_s == 0.0


def test_farther_obstacle_slows_but_does_not_stop():
    wall_x_mm = HALF_LENGTH_MM + 400.0
    twist = make_follower(scan_with_wall(wall_x_mm)).twist_toward(
        STRAIGHT_PATH, FAR_AWAY_POSE, STANDING_MM_S
    )
    assert 0.0 < twist.linear_mm_s < BODY.max_linear_velocity_mm_s


def test_speed_still_stops_within_gap_before_clearance():
    gap_mm = 400.0
    wall_x_mm = HALF_LENGTH_MM + gap_mm
    twist = make_follower(scan_with_wall(wall_x_mm)).twist_toward(
        STRAIGHT_PATH, FAR_AWAY_POSE, STANDING_MM_S
    )
    stopping_mm = STOPPING.stopping_distance_mm(twist.linear_mm_s)
    assert stopping_mm == pytest.approx(wall_x_mm - HALF_LENGTH_MM)


def test_obstacle_beside_corridor_does_not_slow_the_robot():
    beside_mm = BODY.footprint_width_mm / 2 + 100.0
    scan = scan_with_post(HALF_LENGTH_MM + 100.0, beside_mm)
    twist = make_follower(scan).twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE, STANDING_MM_S)
    assert twist.linear_mm_s == pytest.approx(BODY.max_linear_velocity_mm_s)


def test_steers_away_from_a_point_the_side_would_pass_too_close():
    # The plan keeps 250 mm from a point centre, so the side passes it inside the side clearance.
    scan = scan_with_post(HALF_LENGTH_MM + 200.0, BODY.footprint_width_mm / 2 + 20.0)
    twist = make_follower(scan).twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE, STANDING_MM_S)
    assert twist.linear_mm_s > 0.0
    assert twist.angular_deg_s < 0.0


def test_sweeps_the_distance_the_measured_speed_needs_to_stop():
    # The body brakes at the deceleration limit, so a fast robot drives past the lookahead
    # before it can stand. A point its side passes too close there must steer it away.
    moving_mm_s = 900.0
    braking_mm = moving_mm_s**2 / (2.0 * DECELERATION_MM_S2)
    scan = scan_with_post(HALF_LENGTH_MM + 900.0, BODY.footprint_width_mm / 2 + 20.0)
    follower = make_follower(scan)

    standing = follower.twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE, STANDING_MM_S)
    moving = follower.twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE, moving_mm_s)

    assert DEFAULT_LOOKAHEAD_DISTANCE_MM < 900.0 < braking_mm
    assert standing.angular_deg_s == pytest.approx(0.0)
    assert moving.angular_deg_s < 0.0


def test_stops_when_no_arc_keeps_the_side_clearance():
    # A gap 40 mm narrower than the body plus both side clearances, just ahead of the front.
    aside_mm = BODY.footprint_width_mm / 2 + SIDE_CLEARANCE_MM - 20.0
    ahead_mm = HALF_LENGTH_MM + 200.0
    sensors = ScriptedSensorPort()
    sensors.scan = scan_with_posts((ahead_mm, aside_mm), (ahead_mm, -aside_mm))
    follower = PathFollower(BODY, sensors, (LASER_NAME,), STOPPING, SWEEP)
    twist = follower.twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE, STANDING_MM_S)
    assert twist.linear_mm_s == 0.0


def test_obstacle_behind_the_robot_does_not_slow_it():
    scan = scan_with_post(-HALF_LENGTH_MM - 100.0, 0.0)
    twist = make_follower(scan).twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE, STANDING_MM_S)
    assert twist.linear_mm_s == pytest.approx(BODY.max_linear_velocity_mm_s)


@pytest.mark.parametrize(("path_y_mm", "expected_sign"), [(5000.0, 1.0), (-5000.0, -1.0)])
def test_turns_toward_the_path(path_y_mm, expected_sign):
    path = PlannedPath(((0.0, 0.0), (5000.0, path_y_mm)), 7000.0)
    twist = make_follower(clear_scan()).twist_toward(path, Pose(0.0, 0.0, 0.0), STANDING_MM_S)
    assert twist.angular_deg_s * expected_sign > 0.0


def test_large_heading_error_turns_in_place_even_when_blocked():
    # Inside the stopping distance, but outside the circle the front corners sweep.
    follower = make_follower(scan_with_wall(HALF_LENGTH_MM + 140.0))
    path = PlannedPath(((0.0, 0.0), (0.0, 5000.0)), 5000.0)
    twist = follower.twist_toward(path, Pose(0.0, 0.0, 0.0), STANDING_MM_S)
    assert twist.linear_mm_s == 0.0
    assert twist.angular_deg_s == pytest.approx(BODY.max_angular_velocity_deg_s)


def test_brakes_straight_before_it_turns_in_place():
    # The sweep checks a turn on the spot. A turn while the body still slides bends the slide
    # off every checked arc, and it curved the robot into a gap it could not leave.
    path = PlannedPath(((0.0, 0.0), (0.0, 5000.0)), 5000.0)
    twist = make_follower(clear_scan()).twist_toward(path, Pose(0.0, 0.0, 0.0), 600.0)
    assert twist.linear_mm_s == 0.0
    assert twist.angular_deg_s == 0.0


def test_does_not_turn_in_place_when_a_corner_would_swing_into_a_wall():
    # The front corners sweep a 430 mm circle, so a wall 10 mm off the front is inside it.
    follower = make_follower(scan_with_wall(HALF_LENGTH_MM + 10.0))
    path = PlannedPath(((0.0, 0.0), (0.0, 5000.0)), 5000.0)
    twist = follower.twist_toward(path, Pose(0.0, 0.0, 0.0), STANDING_MM_S)
    assert twist.linear_mm_s == 0.0
    assert twist.angular_deg_s == 0.0


def test_no_scan_yet_gives_zero_linear_speed():
    sensors = ScriptedSensorPort()
    follower = PathFollower(BODY, sensors, (LASER_NAME,), STOPPING, SWEEP)
    twist = follower.twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE, STANDING_MM_S)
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
    follower = PathFollower(BODY, ScriptedSensorPort(), (LASER_NAME,), STOPPING, SWEEP)
    assert not follower.is_blocked(STRAIGHT_PATH, FAR_AWAY_POSE)


def test_unknown_laser_error_is_not_swallowed():
    class MissingLaserPort(ScriptedSensorPort):
        def latest_scan(self, laser_name):
            raise KeyError(laser_name)

    follower = PathFollower(BODY, MissingLaserPort(), (LASER_NAME,), STOPPING, SWEEP)
    with pytest.raises(KeyError):
        follower.twist_toward(STRAIGHT_PATH, FAR_AWAY_POSE, STANDING_MM_S)


def test_slows_into_the_path_end():
    short_path = PlannedPath(((0.0, 0.0), (200.0, 0.0)), 200.0)
    twist = make_follower(clear_scan()).twist_toward(short_path, FAR_AWAY_POSE, STANDING_MM_S)
    assert twist.linear_mm_s == pytest.approx((2 * DECELERATION_MM_S2 * 200.0) ** 0.5)


def test_slows_into_a_corner_it_must_turn_in_place_for():
    # The follower sees only the lookahead point, but the body brakes at the deceleration limit.
    # At full speed it slid past a square corner and turned in place against the wall.
    corner_mm = 1200.0
    square_corner = PlannedPath(
        ((0.0, 0.0), (corner_mm, 0.0), (corner_mm, 5000.0)), corner_mm + 5000.0
    )
    twist = make_follower(clear_scan()).twist_toward(square_corner, FAR_AWAY_POSE, STANDING_MM_S)
    assert corner_mm > DEFAULT_LOOKAHEAD_DISTANCE_MM
    assert 0.0 < twist.linear_mm_s <= (2 * DECELERATION_MM_S2 * corner_mm) ** 0.5


def test_slows_into_a_turn_to_the_speed_it_takes_the_turn_at():
    # At full speed the sweep must clear the whole braking distance, and in a narrow passage
    # only the straight arc did, so the robot left the path at a 45 degree bend.
    turn_mm = 900.0
    turn_deg = 30.0
    leg_end_mm = (
        turn_mm + 5000.0 * math.cos(math.radians(turn_deg)),
        5000.0 * math.sin(math.radians(turn_deg)),
    )
    bend = PlannedPath(((0.0, 0.0), (turn_mm, 0.0), leg_end_mm), turn_mm + 5000.0)
    twist = make_follower(clear_scan()).twist_toward(bend, FAR_AWAY_POSE, STANDING_MM_S)
    # The follower speed falls in a straight line to 0 at the turn in place threshold.
    turn_speed_mm_s = BODY.max_linear_velocity_mm_s * (1.0 - turn_deg / 45.0)
    reach_turn_mm_s = (turn_speed_mm_s**2 + 2 * DECELERATION_MM_S2 * turn_mm) ** 0.5
    assert reach_turn_mm_s < BODY.max_linear_velocity_mm_s
    assert twist.linear_mm_s == pytest.approx(reach_turn_mm_s)


def test_drives_at_full_speed_along_a_staircase_path():
    # A grid path turns 45 degrees at each step. Over the lookahead the steps average out.
    staircase = PlannedPath(
        tuple((index * 100.0, (index // 2) * 100.0) for index in range(100)), 11000.0
    )
    along_the_steps = Pose(0.0, 0.0, math.degrees(math.atan2(1.0, 2.0)))
    twist = make_follower(clear_scan()).twist_toward(staircase, along_the_steps, STANDING_MM_S)
    # Faster than a stop within the lookahead allows, so no step counts as a corner.
    assert twist.linear_mm_s > (2 * DECELERATION_MM_S2 * DEFAULT_LOOKAHEAD_DISTANCE_MM) ** 0.5


def test_drives_back_to_an_end_it_overshot():
    # Previously the braking speed came from the arc left on the path, 0 past the end, so a
    # robot facing back to the goal only turned and stood until SecsToFail.
    short_path = PlannedPath(((0.0, 0.0), (200.0, 0.0)), 200.0)
    twist = make_follower(clear_scan()).twist_toward(
        short_path, Pose(300.0, 0.0, 180.0), STANDING_MM_S
    )
    assert twist.linear_mm_s == pytest.approx((2 * DECELERATION_MM_S2 * 100.0) ** 0.5)


@pytest.mark.parametrize("heading_deg", [-170.0, -60.0, -10.0, 0.0, 20.0, 90.0, 179.0])
def test_speeds_never_exceed_body_limits(heading_deg):
    path = PlannedPath(((0.0, 0.0), (3000.0, 4000.0), (9000.0, 4000.0)), 11000.0)
    twist = make_follower(clear_scan()).twist_toward(
        path, Pose(0.0, 0.0, heading_deg), STANDING_MM_S
    )
    assert 0.0 <= twist.linear_mm_s <= BODY.max_linear_velocity_mm_s
    assert abs(twist.angular_deg_s) <= BODY.max_angular_velocity_deg_s


def test_unknown_laser_name_is_rejected_at_construction():
    with pytest.raises(ValueError, match="rear"):
        PathFollower(BODY, ScriptedSensorPort(), ("rear",), STOPPING, SWEEP)


def test_non_positive_lookahead_is_rejected():
    with pytest.raises(ValueError, match="lookahead_distance_mm"):
        PathFollower(
            BODY, ScriptedSensorPort(), (LASER_NAME,), STOPPING, SWEEP, lookahead_distance_mm=0.0
        )
