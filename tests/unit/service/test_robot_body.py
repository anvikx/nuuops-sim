import math

import pytest
from fake_sim_engine import FakeSimEnginePort

from nuuops_sim.model import RobotBodySpec, Twist
from nuuops_sim.service import RobotBody

DT_S = 0.1
WATCHDOG_TIMEOUT_S = 0.5
MAX_FORWARD_MM_S = 1000.0
MAX_REVERSE_MM_S = 300.0
MAX_ANGULAR_DEG_S = 90.0
LINEAR_ACCELERATION_MM_S2 = 500.0
ANGULAR_ACCELERATION_DEG_S2 = 100.0
LINEAR_DECELERATION_MM_S2 = 400.0
ANGULAR_DECELERATION_DEG_S2 = 80.0
EMERGENCY_DECELERATION_MM_S2 = 1000.0
EPSILON = 1e-9


def _spec() -> RobotBodySpec:
    return RobotBodySpec(
        footprint_length_mm=696.0,
        footprint_width_mm=500.0,
        max_linear_velocity_mm_s=MAX_FORWARD_MM_S,
        max_reverse_velocity_mm_s=MAX_REVERSE_MM_S,
        max_angular_velocity_deg_s=MAX_ANGULAR_DEG_S,
        linear_acceleration_mm_s2=LINEAR_ACCELERATION_MM_S2,
        angular_acceleration_deg_s2=ANGULAR_ACCELERATION_DEG_S2,
        linear_deceleration_mm_s2=LINEAR_DECELERATION_MM_S2,
        angular_deceleration_deg_s2=ANGULAR_DECELERATION_DEG_S2,
        emergency_deceleration_mm_s2=EMERGENCY_DECELERATION_MM_S2,
        lasers=(),
    )


@pytest.fixture
def engine() -> FakeSimEnginePort:
    return FakeSimEnginePort()


@pytest.fixture
def body(engine: FakeSimEnginePort) -> RobotBody:
    return RobotBody(engine, _spec(), WATCHDOG_TIMEOUT_S)


def _run_until_sent_linear(
    body: RobotBody,
    engine: FakeSimEnginePort,
    twist: Twist,
    expected_linear_mm_s: float,
) -> None:
    # 20 steps lets both axes finish ramping (slowest: 90 deg/s at 100 deg/s2).
    for _ in range(20):
        body.command_velocity(twist)
        body.step(DT_S)
    assert engine.velocities[-1].linear_mm_s == expected_linear_mm_s


def test_rejects_non_positive_watchdog(engine: FakeSimEnginePort) -> None:
    with pytest.raises(ValueError, match="watchdog_timeout_s"):
        RobotBody(engine, _spec(), 0.0)


def test_clamps_forward_and_angular(body: RobotBody, engine: FakeSimEnginePort) -> None:
    _run_until_sent_linear(body, engine, Twist(5000.0, 500.0), MAX_FORWARD_MM_S)

    assert engine.velocities[-1] == Twist(MAX_FORWARD_MM_S, MAX_ANGULAR_DEG_S)


def test_clamps_reverse_and_negative_angular(body: RobotBody, engine: FakeSimEnginePort) -> None:
    _run_until_sent_linear(body, engine, Twist(-5000.0, -500.0), -MAX_REVERSE_MM_S)

    assert engine.velocities[-1] == Twist(-MAX_REVERSE_MM_S, -MAX_ANGULAR_DEG_S)


def test_ramps_by_at_most_acceleration_per_step(body: RobotBody, engine: FakeSimEnginePort) -> None:
    max_linear_step_mm_s = LINEAR_ACCELERATION_MM_S2 * DT_S
    max_angular_step_deg_s = ANGULAR_ACCELERATION_DEG_S2 * DT_S

    body.command_velocity(Twist(MAX_FORWARD_MM_S, MAX_ANGULAR_DEG_S))
    for _ in range(5):
        body.step(DT_S)

    previous = Twist(0.0, 0.0)
    for sent in engine.velocities:
        assert sent.linear_mm_s - previous.linear_mm_s <= max_linear_step_mm_s + EPSILON
        assert sent.angular_deg_s - previous.angular_deg_s <= max_angular_step_deg_s + EPSILON
        previous = sent
    assert engine.velocities[0].linear_mm_s == pytest.approx(max_linear_step_mm_s)
    assert engine.velocities[-1].linear_mm_s > engine.velocities[0].linear_mm_s


def test_watchdog_holds_until_timeout_then_stops(
    body: RobotBody, engine: FakeSimEnginePort
) -> None:
    body.command_velocity(Twist(MAX_FORWARD_MM_S, 0.0))
    held_steps = round(WATCHDOG_TIMEOUT_S / DT_S)
    for _ in range(held_steps):
        body.step(DT_S)
    still_driving = engine.velocities[-1].linear_mm_s

    for _ in range(20):
        body.step(DT_S)

    assert still_driving == pytest.approx(held_steps * LINEAR_ACCELERATION_MM_S2 * DT_S)
    assert engine.velocities[-1].linear_mm_s == 0.0
    speeds = [sent.linear_mm_s for sent in engine.velocities]
    assert speeds[held_steps] < still_driving


def test_renewed_command_keeps_watchdog_quiet(body: RobotBody, engine: FakeSimEnginePort) -> None:
    for _ in range(50):
        body.command_velocity(Twist(MAX_FORWARD_MM_S, 0.0))
        body.step(DT_S)

    assert engine.velocities[-1].linear_mm_s == MAX_FORWARD_MM_S


def test_stop_decelerates_within_expected_steps(body: RobotBody, engine: FakeSimEnginePort) -> None:
    _run_until_sent_linear(body, engine, Twist(MAX_FORWARD_MM_S, 0.0), MAX_FORWARD_MM_S)
    body.stop()
    expected_steps = math.ceil(MAX_FORWARD_MM_S / LINEAR_DECELERATION_MM_S2 / DT_S)

    for _ in range(expected_steps - 1):
        body.step(DT_S)
    assert engine.velocities[-1].linear_mm_s > 0.0
    body.step(DT_S)

    assert engine.velocities[-1].linear_mm_s == 0.0


def test_slowing_uses_deceleration_not_acceleration(
    body: RobotBody, engine: FakeSimEnginePort
) -> None:
    _run_until_sent_linear(body, engine, Twist(MAX_FORWARD_MM_S, 0.0), MAX_FORWARD_MM_S)
    body.command_velocity(Twist(MAX_FORWARD_MM_S / 2, 0.0))
    body.step(DT_S)

    assert engine.velocities[-1].linear_mm_s == pytest.approx(
        MAX_FORWARD_MM_S - LINEAR_DECELERATION_MM_S2 * DT_S
    )


def test_emergency_stop_ramps_at_emergency_deceleration(
    body: RobotBody, engine: FakeSimEnginePort
) -> None:
    _run_until_sent_linear(body, engine, Twist(MAX_FORWARD_MM_S, 0.0), MAX_FORWARD_MM_S)
    body.emergency_stop()
    body.step(DT_S)

    assert engine.velocities[-1].linear_mm_s == pytest.approx(
        MAX_FORWARD_MM_S - EMERGENCY_DECELERATION_MM_S2 * DT_S
    )
    emergency_steps = math.ceil(MAX_FORWARD_MM_S / EMERGENCY_DECELERATION_MM_S2 / DT_S)
    for _ in range(emergency_steps - 1):
        body.step(DT_S)
    assert engine.velocities[-1].linear_mm_s == 0.0


def test_command_after_emergency_stop_uses_normal_ramp_again(
    body: RobotBody, engine: FakeSimEnginePort
) -> None:
    _run_until_sent_linear(body, engine, Twist(MAX_FORWARD_MM_S, 0.0), MAX_FORWARD_MM_S)
    body.emergency_stop()
    body.command_velocity(Twist(0.0, 0.0))
    body.step(DT_S)

    assert engine.velocities[-1].linear_mm_s == pytest.approx(
        MAX_FORWARD_MM_S - LINEAR_DECELERATION_MM_S2 * DT_S
    )


def test_odometry_distance_after_constant_twist(body: RobotBody, engine: FakeSimEnginePort) -> None:
    _run_until_sent_linear(body, engine, Twist(MAX_FORWARD_MM_S, 0.0), MAX_FORWARD_MM_S)
    start_distance_mm = body.odometry().distance_mm
    steps = 10

    for _ in range(steps):
        body.command_velocity(Twist(MAX_FORWARD_MM_S, 0.0))
        body.step(DT_S)

    travelled_mm = body.odometry().distance_mm - start_distance_mm
    assert travelled_mm == pytest.approx(MAX_FORWARD_MM_S * DT_S * steps)
    assert body.odometry().twist == Twist(MAX_FORWARD_MM_S, 0.0)


def test_odometry_pose_follows_heading(body: RobotBody, engine: FakeSimEnginePort) -> None:
    engine.set_body_velocity(Twist(100.0, 0.0))
    for _ in range(10):
        body.step(DT_S)
        engine.set_body_velocity(Twist(100.0, 0.0))

    pose = body.odometry().pose
    assert pose.x_mm == pytest.approx(100.0)
    assert pose.y_mm == pytest.approx(0.0)
