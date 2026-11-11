"""Behaviour every SimEnginePort adapter must show, checked through the port only.

Not covered because the port docstring does not promise it: errors before reset,
rejection of a dt other than the engine step time.
"""

import dataclasses
import math
from collections.abc import Callable

import pytest
from contract_world import (
    ANGULAR_ACCELERATION_DEG_S2,
    EAST_WALL_X_MM,
    FRONT_LASER,
    FRONT_LASER_CENTRE_BEAM_INDEX,
    LINEAR_ACCELERATION_MM_S2,
    MAX_LINEAR_VELOCITY_MM_S,
    MAX_REVERSE_VELOCITY_MM_S,
    NORTH_WALL_Y_MM,
    STEP_TIME_S,
    make_body,
    make_walled_room,
)

from nuuops_sim.model import CircleShape, EngineCapabilityError, ObstaclePose, Pose, Twist
from nuuops_sim.port import SimEnginePort

POSITION_TOLERANCE_MM = 1.0
HEADING_TOLERANCE_DEG = 0.1
CELL_TOLERANCE_MM = 20.0
OBSTACLE_RADIUS_MM = 300.0
FRONT_WALL_RANGE_MM = EAST_WALL_X_MM - FRONT_LASER.mount_x_mm
RAMP_VELOCITY_STEP_MM_S = LINEAR_ACCELERATION_MM_S2 * STEP_TIME_S
LONG_RUN_STEP_COUNT = 100
SIDE_BEAM_INDEX = FRONT_LASER.beam_count - 1


def run_steps(engine: SimEnginePort, step_count: int) -> None:
    for _ in range(step_count):
        engine.step(STEP_TIME_S)


def command(engine: SimEnginePort, linear_mm_s: float = 0.0, angular_deg_s: float = 0.0) -> None:
    engine.set_body_velocity(Twist(linear_mm_s=linear_mm_s, angular_deg_s=angular_deg_s))


def centre_beam_range_mm(engine: SimEnginePort) -> float:
    engine.step(STEP_TIME_S)
    return float(engine.cast_rays(FRONT_LASER)[FRONT_LASER_CENTRE_BEAM_INDEX])


def test_reset_places_the_robot_at_the_start_pose_at_rest(
    engine_factory: Callable[[], SimEnginePort],
) -> None:
    start = Pose(1500.0, -200.0, 90.0)
    engine = engine_factory()

    engine.reset(make_walled_room(), make_body(), start)

    pose = engine.true_pose()
    assert pose.x_mm == pytest.approx(start.x_mm, abs=POSITION_TOLERANCE_MM)
    assert pose.y_mm == pytest.approx(start.y_mm, abs=POSITION_TOLERANCE_MM)
    assert pose.heading_deg == pytest.approx(start.heading_deg, abs=HEADING_TOLERANCE_DEG)
    assert engine.true_velocity() == Twist(0.0, 0.0)


def test_reset_discards_the_motion_of_the_previous_run(engine: SimEnginePort) -> None:
    command(engine, linear_mm_s=MAX_LINEAR_VELOCITY_MM_S)
    run_steps(engine, 10)

    engine.reset(make_walled_room(), make_body(), Pose(0.0, 0.0, 0.0))
    run_steps(engine, 10)

    assert engine.true_pose().x_mm == pytest.approx(0.0, abs=POSITION_TOLERANCE_MM)


def test_zero_twist_keeps_the_pose_fixed(engine: SimEnginePort) -> None:
    command(engine)
    run_steps(engine, 10)

    pose = engine.true_pose()
    assert pose.x_mm == pytest.approx(0.0, abs=POSITION_TOLERANCE_MM)
    assert pose.y_mm == pytest.approx(0.0, abs=POSITION_TOLERANCE_MM)
    assert pose.heading_deg == pytest.approx(0.0, abs=HEADING_TOLERANCE_DEG)


def test_forward_twist_ramps_speed_by_at_most_the_acceleration_per_step(
    engine: SimEnginePort,
) -> None:
    command(engine, linear_mm_s=MAX_LINEAR_VELOCITY_MM_S)
    previous_speed_mm_s = 0.0

    for _ in range(LONG_RUN_STEP_COUNT):
        engine.step(STEP_TIME_S)
        speed_mm_s = engine.true_velocity().linear_mm_s
        assert speed_mm_s - previous_speed_mm_s <= RAMP_VELOCITY_STEP_MM_S + 1e-6
        assert speed_mm_s <= MAX_LINEAR_VELOCITY_MM_S + 1e-6
        previous_speed_mm_s = speed_mm_s

    assert previous_speed_mm_s == pytest.approx(MAX_LINEAR_VELOCITY_MM_S)


def test_forward_twist_travels_the_distance_the_acceleration_ramp_allows(
    engine: SimEnginePort,
) -> None:
    target_mm_s = 300.0
    step_count = 20
    command(engine, linear_mm_s=target_mm_s)
    run_steps(engine, step_count)

    speeds_mm_s = [
        min(target_mm_s, RAMP_VELOCITY_STEP_MM_S * step) for step in range(1, step_count + 1)
    ]
    # Engines may integrate with the new or the old speed. The two differ by half a
    # velocity step per ramp step, so that is the widest gap that is still correct.
    ramp_step_count = round(target_mm_s / RAMP_VELOCITY_STEP_MM_S)
    tolerance_mm = ramp_step_count * RAMP_VELOCITY_STEP_MM_S * STEP_TIME_S / 2.0
    expected_distance_mm = sum(speeds_mm_s) * STEP_TIME_S
    assert engine.true_pose().x_mm == pytest.approx(expected_distance_mm, abs=tolerance_mm)


@pytest.mark.parametrize(
    ("angular_deg_s", "turn_sign"),
    [(90.0, 1.0), (-90.0, -1.0)],
    ids=["counter_clockwise", "clockwise"],
)
def test_angular_twist_turns_in_the_commanded_direction(
    engine: SimEnginePort,
    angular_deg_s: float,
    turn_sign: float,
) -> None:
    command(engine, angular_deg_s=angular_deg_s)
    run_steps(engine, 10)

    pose = engine.true_pose()
    ramp_deg = ANGULAR_ACCELERATION_DEG_S2 * STEP_TIME_S * STEP_TIME_S
    assert turn_sign * pose.heading_deg > ramp_deg
    assert pose.x_mm == pytest.approx(0.0, abs=POSITION_TOLERANCE_MM)
    assert pose.y_mm == pytest.approx(0.0, abs=POSITION_TOLERANCE_MM)


@pytest.mark.parametrize(
    ("requested_mm_s", "limit_mm_s"),
    [
        (10 * MAX_LINEAR_VELOCITY_MM_S, MAX_LINEAR_VELOCITY_MM_S),
        (-10 * MAX_REVERSE_VELOCITY_MM_S, -MAX_REVERSE_VELOCITY_MM_S),
    ],
    ids=["forward", "reverse"],
)
def test_velocity_is_clipped_to_the_body_limit(
    engine: SimEnginePort,
    requested_mm_s: float,
    limit_mm_s: float,
) -> None:
    command(engine, linear_mm_s=requested_mm_s)
    run_steps(engine, LONG_RUN_STEP_COUNT)

    assert engine.true_velocity().linear_mm_s == pytest.approx(limit_mm_s)


def test_angular_velocity_is_clipped_to_the_body_limit(engine: SimEnginePort) -> None:
    command(engine, angular_deg_s=10 * make_body().max_angular_velocity_deg_s)
    run_steps(engine, LONG_RUN_STEP_COUNT)

    assert engine.true_velocity().angular_deg_s == pytest.approx(
        make_body().max_angular_velocity_deg_s,
    )


def test_cast_rays_returns_one_bounded_range_in_mm_per_beam(engine: SimEnginePort) -> None:
    engine.step(STEP_TIME_S)

    ranges_mm = engine.cast_rays(FRONT_LASER)

    assert len(ranges_mm) == FRONT_LASER.beam_count
    assert all(math.isfinite(range_mm) for range_mm in ranges_mm)
    assert ranges_mm.max() <= FRONT_LASER.max_range_mm
    assert ranges_mm.min() > 0.0


def test_beams_at_the_side_measure_the_side_wall(engine: SimEnginePort) -> None:
    engine.step(STEP_TIME_S)

    ranges_mm = engine.cast_rays(FRONT_LASER)

    # Beam 180 points at +90 deg, straight at the north wall from the laser mount.
    assert ranges_mm[SIDE_BEAM_INDEX] == pytest.approx(NORTH_WALL_Y_MM, abs=CELL_TOLERANCE_MM)


def test_centre_beam_measures_the_distance_to_the_wall_from_the_laser_mount(
    engine: SimEnginePort,
) -> None:
    assert centre_beam_range_mm(engine) == pytest.approx(FRONT_WALL_RANGE_MM, abs=CELL_TOLERANCE_MM)


def test_obstacle_in_front_shortens_the_centre_beam_and_removal_restores_it(
    engine: SimEnginePort,
) -> None:
    obstacle_x_mm = 2000.0
    engine.set_obstacle_poses(
        [ObstaclePose("person_1", obstacle_x_mm, 0.0, 0.0, CircleShape(OBSTACLE_RADIUS_MM))]
    )
    blocked_range_mm = centre_beam_range_mm(engine)

    engine.set_obstacle_poses([])
    restored_range_mm = centre_beam_range_mm(engine)

    expected_blocked_mm = obstacle_x_mm - OBSTACLE_RADIUS_MM - FRONT_LASER.mount_x_mm
    assert blocked_range_mm == pytest.approx(expected_blocked_mm, abs=CELL_TOLERANCE_MM)
    assert restored_range_mm == pytest.approx(FRONT_WALL_RANGE_MM, abs=CELL_TOLERANCE_MM)


def test_check_supports_rejects_a_body_with_more_lasers_than_the_engine_allows(
    engine: SimEnginePort,
) -> None:
    capabilities = engine.capabilities()
    extra_lasers = tuple(
        dataclasses.replace(FRONT_LASER, name=f"laser_{index}")
        for index in range(capabilities.max_laser_count + 1)
    )

    with pytest.raises(EngineCapabilityError):
        capabilities.check_supports(make_body(extra_lasers))


def test_reads_before_reset_raise(engine_factory: Callable[[], SimEnginePort]) -> None:
    fresh_engine = engine_factory()

    with pytest.raises(RuntimeError):
        fresh_engine.true_pose()
    with pytest.raises(RuntimeError):
        fresh_engine.step(STEP_TIME_S)


def test_step_rejects_a_dt_other_than_the_step_time(engine: SimEnginePort) -> None:
    with pytest.raises(ValueError, match="step time"):
        engine.step(STEP_TIME_S / 2)
