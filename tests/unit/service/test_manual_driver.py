import numpy as np
from corridor_scene import CORRIDOR_HALF_WIDTH_MM, GOAL_FAR, START
from navigation_rig import FRONT_CLEARANCE_MM, TICK_S, WATCHDOG_TIMEOUT_S
from test_navigation_controller import SPEC, make_rig

from nuuops_sim.event import Interrupted
from nuuops_sim.model import ManualDriveRequest, RobotActivity
from nuuops_sim.port import ManualDriveInput
from nuuops_sim.service import MANUAL_SPEED_RATIO, ManualDriver, ObstacleSpeedLimiter

FORWARD = ManualDriveRequest(linear_sign=1, angular_sign=0)
BACKWARD = ManualDriveRequest(linear_sign=-1, angular_sign=0)
LEFT = ManualDriveRequest(linear_sign=0, angular_sign=1)
NO_DRIVE = ManualDriveRequest(linear_sign=0, angular_sign=0)
SETTLE_S = 3.0
# Shorter than the 0.5 s watchdog, which would stop the body without the driver.
BEFORE_WATCHDOG_S = WATCHDOG_TIMEOUT_S - 0.2
WALL_X_MM = 3000.0
WALL_AHEAD_MM = np.array([[WALL_X_MM, -CORRIDOR_HALF_WIDTH_MM, WALL_X_MM, CORRIDOR_HALF_WIDTH_MM]])
# 1.65 m to the wall at 250 mm/s is under 7 s: the rest is time to hit it.
INTO_WALL_S = 15.0


class HeldKeys(ManualDriveInput):
    def __init__(self) -> None:
        self.held = NO_DRIVE

    def request(self) -> ManualDriveRequest:
        return self.held


class Teleop:
    """The navigation rig with the manual driver stepped first, as the tick loop does."""

    def __init__(self, extra_segments_mm: np.ndarray | None = None) -> None:
        self.rig = make_rig(extra_segments_mm)
        self.keys = HeldKeys()
        limiter = ObstacleSpeedLimiter(
            SPEC, self.rig.sensors, self.rig.laser_names, self.rig.stopping
        )
        self.driver = ManualDriver(self.rig.controller, self.keys, SPEC, limiter)

    def run_for(self, duration_s: float) -> None:
        for _ in range(round(duration_s / TICK_S)):
            self.driver.step()
            self.rig.tick()


def test_held_key_drives_at_the_manual_speed() -> None:
    teleop = Teleop()
    teleop.keys.held = FORWARD

    teleop.run_for(SETTLE_S)

    expected_mm_s = MANUAL_SPEED_RATIO * SPEC.max_linear_velocity_mm_s
    assert teleop.rig.body.odometry().twist.linear_mm_s == expected_mm_s
    assert teleop.rig.controller.activity is RobotActivity.DRIVING


def test_reverse_uses_the_reverse_limit() -> None:
    teleop = Teleop()
    teleop.keys.held = BACKWARD

    teleop.run_for(SETTLE_S)

    expected_mm_s = -MANUAL_SPEED_RATIO * SPEC.max_reverse_velocity_mm_s
    assert teleop.rig.body.odometry().twist.linear_mm_s == expected_mm_s


def test_turn_key_turns_left() -> None:
    teleop = Teleop()
    teleop.keys.held = LEFT

    teleop.run_for(SETTLE_S)

    expected_deg_s = MANUAL_SPEED_RATIO * SPEC.max_angular_velocity_deg_s
    assert teleop.rig.body.odometry().twist.angular_deg_s == expected_deg_s


def test_release_stops_before_the_watchdog_would() -> None:
    teleop = Teleop()
    teleop.keys.held = FORWARD
    teleop.run_for(SETTLE_S)

    teleop.keys.held = NO_DRIVE
    teleop.run_for(BEFORE_WATCHDOG_S)

    expected_mm_s = MANUAL_SPEED_RATIO * SPEC.max_linear_velocity_mm_s
    assert teleop.rig.body.odometry().twist.linear_mm_s < expected_mm_s


def test_keys_do_nothing_while_a_goto_runs() -> None:
    teleop = Teleop()
    teleop.rig.controller.go_to_goal(GOAL_FAR.name)
    teleop.keys.held = LEFT

    teleop.run_for(SETTLE_S)

    assert teleop.rig.controller.activity is RobotActivity.GOING_TO_GOAL
    assert Interrupted not in teleop.rig.listener.event_types()


def test_goto_takes_control_from_held_keys() -> None:
    teleop = Teleop()
    teleop.keys.held = FORWARD
    teleop.run_for(SETTLE_S)

    teleop.rig.controller.go_to_goal(GOAL_FAR.name)
    teleop.keys.held = NO_DRIVE
    teleop.run_for(SETTLE_S)

    # Releasing the key during the goto must not send the stop that would interrupt it.
    assert teleop.rig.controller.activity is RobotActivity.GOING_TO_GOAL
    assert Interrupted not in teleop.rig.listener.event_types()


def test_forward_key_stops_before_a_wall() -> None:
    # The scene lets the robot pass through walls, and the real LD-90 laser safety stops a
    # hand driven robot, so the driver must stop it short of the wall.
    teleop = Teleop(WALL_AHEAD_MM)
    teleop.keys.held = FORWARD

    teleop.run_for(INTO_WALL_S)

    front_x_mm = teleop.rig.engine.true_pose().x_mm + SPEC.footprint_length_mm / 2.0
    assert front_x_mm > START.x_mm + 1000.0
    assert WALL_X_MM - front_x_mm >= FRONT_CLEARANCE_MM
    assert teleop.rig.body.odometry().twist.linear_mm_s == 0.0


def test_turn_key_still_turns_at_a_wall() -> None:
    # A pivot does not close the gap, and it is the only way to face away from the wall.
    teleop = Teleop(WALL_AHEAD_MM)
    teleop.keys.held = FORWARD
    teleop.run_for(INTO_WALL_S)

    teleop.keys.held = LEFT
    teleop.run_for(SETTLE_S)

    expected_deg_s = MANUAL_SPEED_RATIO * SPEC.max_angular_velocity_deg_s
    assert teleop.rig.body.odometry().twist.angular_deg_s == expected_deg_s
