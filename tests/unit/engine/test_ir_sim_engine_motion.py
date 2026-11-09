import pytest
from engine_helpers import CENTRE_LASER, make_body, make_world

from nuuops_sim.engine import IRSimEngine
from nuuops_sim.model import Pose, Twist

TICK_S = 0.1
TARGET_MM_S = 300.0
ACCELERATION_MM_S2 = 250.0
RAMP_TICKS = 12
RUN_TICKS = 20
TRAIL_BOUND = 5


def run_ticks(engine: IRSimEngine, tick_count: int) -> None:
    for _ in range(tick_count):
        engine.step(TICK_S)


def test_constant_twist_travels_the_distance_the_acceleration_ramp_allows(engine):
    # Velocity gains 25 mm/s per tick, so 300 mm/s is reached after 12 ticks. Each tick moves
    # the new velocity times 0.1 s. If acce were read in another unit this distance changes.
    engine.set_body_velocity(Twist(linear_mm_s=TARGET_MM_S, angular_deg_s=0.0))
    run_ticks(engine, RUN_TICKS)

    ramp_mm = sum(ACCELERATION_MM_S2 * TICK_S * tick * TICK_S for tick in range(1, RAMP_TICKS + 1))
    cruise_mm = TARGET_MM_S * TICK_S * (RUN_TICKS - RAMP_TICKS)

    assert engine.true_pose().x_mm == pytest.approx(ramp_mm + cruise_mm, abs=0.01)
    assert engine.true_velocity().linear_mm_s == pytest.approx(TARGET_MM_S)


def test_turn_in_place_changes_heading_with_angular_ramp(engine):
    engine.set_body_velocity(Twist(linear_mm_s=0.0, angular_deg_s=90.0))
    run_ticks(engine, 20)

    pose = engine.true_pose()
    # 27 deg/s gained per tick, 90 deg/s after 4 ticks: ramp 0.1 * (27 + 54 + 81 + 90) deg.
    expected_heading_deg = 0.1 * (27 + 54 + 81 + 90) + 0.1 * 90 * 16
    assert pose.heading_deg == pytest.approx(expected_heading_deg, abs=0.01)
    assert pose.x_mm == pytest.approx(0.0, abs=0.01)


def test_step_rejects_a_dt_other_than_the_configured_step(engine):
    with pytest.raises(ValueError, match="step time"):
        engine.step(0.05)


def test_robot_keeps_moving_after_touching_a_wall():
    engine = IRSimEngine()
    engine.reset(make_world(wall_x_mm=500.0), make_body(CENTRE_LASER), Pose(0.0, 0.0, 0.0))
    engine.set_body_velocity(Twist(linear_mm_s=400.0, angular_deg_s=0.0))
    run_ticks(engine, 60)

    assert engine.true_pose().x_mm > 500.0


def test_methods_fail_before_reset():
    with pytest.raises(RuntimeError, match="reset"):
        IRSimEngine().true_pose()


def test_trail_history_stays_bounded(engine, monkeypatch):
    # IR-SIM appends one state per step and never drops any, so a long run would grow
    # without end.
    monkeypatch.setattr("nuuops_sim.engine.ir_sim_engine.TRAIL_STATE_COUNT", TRAIL_BOUND)
    engine.set_body_velocity(Twist(linear_mm_s=TARGET_MM_S, angular_deg_s=0.0))
    run_ticks(engine, RUN_TICKS)

    assert len(engine._require_scene().robot.trajectory) == TRAIL_BOUND
