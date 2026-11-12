import math

import pytest

from nuuops_sim.service import RobotTemperatureModel

IDLE_DEG_C = 34.0
DRIVE_RISE_DEG_C = 8.0
TIME_CONSTANT_S = 600.0
MAX_SPEED_MM_S = 1000.0
# After one time constant a first order lag covers 1 - 1/e of the step.
ONE_TIME_CONSTANT_SHARE = 1.0 - math.exp(-1.0)


def _model() -> RobotTemperatureModel:
    return RobotTemperatureModel(IDLE_DEG_C, DRIVE_RISE_DEG_C, TIME_CONSTANT_S, MAX_SPEED_MM_S)


def _run(model: RobotTemperatureModel, seconds: float, speed_mm_s: float) -> None:
    for _ in range(round(seconds / 0.1)):
        model.step(0.1, speed_mm_s)


def test_a_parked_robot_stays_at_the_idle_temperature() -> None:
    model = _model()

    _run(model, 60.0, 0.0)

    assert model.temperature_deg_c == IDLE_DEG_C


def test_full_speed_warms_by_the_lag_share_after_one_time_constant() -> None:
    # The warm up is gradual, so a short drive does not jump the reading.
    model = _model()

    _run(model, TIME_CONSTANT_S, MAX_SPEED_MM_S)

    expected_deg_c = IDLE_DEG_C + DRIVE_RISE_DEG_C * ONE_TIME_CONSTANT_SHARE
    assert model.temperature_deg_c == pytest.approx(expected_deg_c, abs=0.01)


def test_half_speed_settles_at_half_the_rise() -> None:
    model = _model()

    _run(model, 20 * TIME_CONSTANT_S, MAX_SPEED_MM_S / 2)

    assert model.temperature_deg_c == pytest.approx(IDLE_DEG_C + DRIVE_RISE_DEG_C / 2, abs=0.01)


def test_reverse_driving_warms_like_forward_driving() -> None:
    forward = _model()
    reverse = _model()

    _run(forward, 60.0, 200.0)
    _run(reverse, 60.0, -200.0)

    assert reverse.temperature_deg_c == forward.temperature_deg_c


def test_a_stopped_robot_cools_back_toward_idle() -> None:
    model = _model()
    _run(model, TIME_CONSTANT_S, MAX_SPEED_MM_S)
    warm_deg_c = model.temperature_deg_c

    _run(model, TIME_CONSTANT_S, 0.0)

    assert IDLE_DEG_C < model.temperature_deg_c < warm_deg_c


def test_one_long_step_equals_many_short_steps() -> None:
    # The step is exact for a held speed, so the tick length does not change the curve.
    short_steps = _model()
    long_step = _model()

    _run(short_steps, 300.0, MAX_SPEED_MM_S)
    long_step.step(300.0, MAX_SPEED_MM_S)

    assert long_step.temperature_deg_c == pytest.approx(short_steps.temperature_deg_c)


@pytest.mark.parametrize(
    ("drive_rise_deg_c", "time_constant_s", "max_speed_mm_s"),
    [
        (-1.0, TIME_CONSTANT_S, MAX_SPEED_MM_S),
        (DRIVE_RISE_DEG_C, 0.0, MAX_SPEED_MM_S),
        (DRIVE_RISE_DEG_C, TIME_CONSTANT_S, 0.0),
    ],
)
def test_invalid_settings_are_rejected(
    drive_rise_deg_c: float, time_constant_s: float, max_speed_mm_s: float
) -> None:
    with pytest.raises(ValueError, match="must be"):
        RobotTemperatureModel(IDLE_DEG_C, drive_rise_deg_c, time_constant_s, max_speed_mm_s)
