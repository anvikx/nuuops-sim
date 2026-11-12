from unittest.mock import patch

import numpy as np
import pytest
from corridor_scene import (
    GOAL_FAR,
    GOAL_NEAR,
    GOAL_TURNED,
    ROUTE_ALL,
    START,
    corridor_segments_mm,
    corridor_world,
    phantom_wall_mm,
    scan_segments,
)
from engine_sensor_port import EngineSensorPort
from kinematic_sim_engine import KinematicSimEngine
from navigation_rig import RULES, TICK_S, NavigationRig
from sensing_helpers import make_laser

from nuuops_sim.event import (
    Arrived,
    ArrivedAtPoint,
    EStopChanged,
    FailedGoingTo,
    FailedGoingToPoint,
    GoingTo,
    GoingToPoint,
    Interrupted,
    PatrolFinished,
    PatrolStarted,
    Stopped,
    Stopping,
)
from nuuops_sim.model import EStopState, PatrolMode, Pose, RobotActivity, RobotBodySpec, Twist

LASER = make_laser()
SPEC = RobotBodySpec(
    696.0, 500.0, 500.0, 210.0, 140.0, 250.0, 270.0, 300.0, 150.0, 1300.0, (LASER,)
)
TRAVEL_LIMIT_S = 60.0
# Start to Far on a clear corridor takes 20 s. A wait for SecsToFail adds 15 s more.
CLEAR_DRIVE_TO_FAR_S = 20.0
# 9 m at 500 mm/s is 18 s plus ramps and the final turn: 40 s leaves room, a stall does not fit.
LONG_DRIVE_LIMIT_S = 40.0


def make_rig(extra_segments_mm=None, seed: int = 0) -> NavigationRig:
    segments_mm = corridor_segments_mm()
    if extra_segments_mm is not None:
        segments_mm = np.vstack([segments_mm, extra_segments_mm])
    engine = KinematicSimEngine(START)
    sensors = EngineSensorPort(engine, lambda _name, pose: scan_segments(pose, LASER, segments_mm))
    return NavigationRig(corridor_world(), engine, SPEC, sensors, seed=seed)


def types(rig: NavigationRig) -> list[type]:
    return rig.listener.event_types()


def test_goto_arrives_with_heading_aligned() -> None:
    rig = make_rig()

    rig.controller.go_to_goal("Turned")
    rig.run_until(Arrived, LONG_DRIVE_LIMIT_S)

    assert types(rig) == [GoingTo, Arrived]
    pose = rig.engine.true_pose()
    assert pose.distance_to(GOAL_TURNED.pose) <= RULES.arrival_position_tolerance_mm
    assert abs(pose.heading_deg - 90.0) <= RULES.arrival_heading_tolerance_deg
    assert rig.controller.activity is RobotActivity.ARRIVED


def test_planned_path_is_known_only_while_a_goto_runs() -> None:
    # The sim window draws this path, so a stale one after arrival would mislead the viewer.
    rig = make_rig()
    assert rig.controller.planned_waypoints_mm == ()

    rig.controller.go_to_goal("Near")

    waypoints_mm = rig.controller.planned_waypoints_mm
    assert waypoints_mm[-1] == pytest.approx((GOAL_NEAR.pose.x_mm, GOAL_NEAR.pose.y_mm))

    rig.run_until(Arrived, TRAVEL_LIMIT_S)

    assert rig.controller.planned_waypoints_mm == ()


def test_goto_reports_activity_while_driving() -> None:
    rig = make_rig()

    rig.controller.go_to_goal("Near")
    rig.run_for(1.0)

    assert rig.controller.activity is RobotActivity.GOING_TO_GOAL
    assert rig.controller.activity_target_name == "Near"
    assert rig.engine.true_pose().x_mm > START.x_mm


def test_arrival_waits_for_the_body_to_rest() -> None:
    rig = make_rig()

    rig.controller.go_to_goal("Near")
    rig.run_until(Arrived, LONG_DRIVE_LIMIT_S)

    assert abs(rig.body.odometry().twist.linear_mm_s) <= RULES.rest_linear_mm_s


def test_new_goto_interrupts_the_running_one() -> None:
    rig = make_rig()
    rig.controller.go_to_goal("Far")
    rig.run_for(2.0)

    rig.controller.go_to_goal("Near")

    first, second, third = rig.listener.events
    assert first == GoingTo(first.stamp_us, "Far")
    assert second == Interrupted(second.stamp_us, first)
    assert third == GoingTo(third.stamp_us, "Near")
    assert rig.controller.activity_target_name == "Near"


def test_interrupting_goto_still_reaches_the_new_goal() -> None:
    rig = make_rig()
    rig.controller.go_to_goal("Far")
    rig.run_for(2.0)

    rig.controller.go_to_goal("Near")
    rig.run_until(Arrived, LONG_DRIVE_LIMIT_S)

    assert rig.listener.events[-1] == Arrived(rig.listener.events[-1].stamp_us, "Near")


def test_stop_reports_stopping_then_stopped_after_the_body_rests() -> None:
    rig = make_rig()
    rig.controller.go_to_goal("Far")
    rig.run_for(5.0)
    assert abs(rig.body.odometry().twist.linear_mm_s) > RULES.rest_linear_mm_s

    rig.controller.stop()
    assert types(rig)[-2:] == [Interrupted, Stopping]
    assert rig.controller.activity is RobotActivity.STOPPING
    stop_tick = rig.tick_count
    rig.run_until(Stopped, 10.0)

    assert types(rig)[-3:] == [Interrupted, Stopping, Stopped]
    # 500 mm/s at 300 mm/s2 takes about 1.7 s: Stopped is neither instant nor late.
    stop_time_s = (rig.tick_count - stop_tick) * TICK_S
    assert 1.0 <= stop_time_s <= 3.0
    assert rig.controller.activity is RobotActivity.STOPPED


def test_stopped_robot_stays_where_it_stopped() -> None:
    rig = make_rig()
    rig.controller.go_to_goal("Far")
    rig.run_for(5.0)
    rig.controller.stop()
    rig.run_until(Stopped, 10.0)
    rest_pose = rig.engine.true_pose()

    rig.run_for(3.0)

    assert rig.engine.true_pose().distance_to(rest_pose) < 1.0


def test_stop_while_idle_says_nothing() -> None:
    rig = make_rig()

    rig.controller.stop()

    assert rig.listener.events == []


def test_cancel_stops_like_stop() -> None:
    rig = make_rig()
    rig.controller.go_to_goal("Far")
    rig.run_for(2.0)

    rig.controller.cancel()
    rig.run_until(Stopped, 10.0)

    assert types(rig)[-3:] == [Interrupted, Stopping, Stopped]


def test_unknown_goal_raises_before_any_event() -> None:
    rig = make_rig()

    with pytest.raises(KeyError):
        rig.controller.go_to_goal("Nowhere")

    assert rig.listener.events == []
    assert rig.controller.activity is RobotActivity.IDLE


def test_unknown_route_raises_before_any_event() -> None:
    rig = make_rig()

    with pytest.raises(KeyError):
        rig.controller.patrol("Nowhere", PatrolMode.ONCE)

    assert rig.listener.events == []


def test_goto_point_arrives_at_point() -> None:
    rig = make_rig()
    target = Pose(3000.0, 500.0, 0.0)

    rig.controller.go_to_point(target)
    rig.run_until(ArrivedAtPoint, LONG_DRIVE_LIMIT_S)

    assert types(rig) == [GoingToPoint, ArrivedAtPoint]
    assert rig.engine.true_pose().distance_to(target) <= RULES.arrival_position_tolerance_mm


def test_goto_point_inside_a_wall_fails_with_no_path() -> None:
    rig = make_rig()
    inside_wall = Pose(3000.0, 1450.0, 0.0)

    rig.controller.go_to_point(inside_wall)

    assert rig.listener.events[0] == GoingToPoint(rig.stamp_us, inside_wall)
    assert rig.listener.events[1] == FailedGoingToPoint(rig.stamp_us, inside_wall, "no path")
    assert rig.controller.activity is RobotActivity.FAILED


def test_sealed_path_replans_then_fails_after_the_retry_budget() -> None:
    rig = make_rig(phantom_wall_mm(6000.0))
    replans = []
    real_replan = rig.planner.replan

    def counting_replan(start, target):
        replans.append(rig.elapsed_s)
        return real_replan(start, target)

    with patch.object(rig.planner, "replan", counting_replan):
        rig.controller.go_to_goal("Far")
        rig.run_until(FailedGoingTo, TRAVEL_LIMIT_S * 2)

    failure = rig.listener.events[-1]
    assert failure == FailedGoingTo(failure.stamp_us, "Far", "no progress")
    # Each blocked second tries a reroute as well, and none of them may reset the budget.
    assert len(replans) > RULES.replan_attempt_limit
    # (limit + 1) timer periods is the floor. The drive toward the wall comes on top.
    floor_s = (RULES.replan_attempt_limit + 1) * RULES.seconds_to_fail_s
    assert floor_s <= rig.elapsed_s <= floor_s + 15.0
    assert rig.controller.activity is RobotActivity.FAILED


def box_mm(centre_x_mm: float, centre_y_mm: float, half_side_mm: float) -> np.ndarray:
    """A square box the static map does not hold."""
    low_x, high_x = centre_x_mm - half_side_mm, centre_x_mm + half_side_mm
    low_y, high_y = centre_y_mm - half_side_mm, centre_y_mm + half_side_mm
    return np.array(
        [
            [low_x, low_y, high_x, low_y],
            [high_x, low_y, high_x, high_y],
            [high_x, high_y, low_x, high_y],
            [low_x, high_y, low_x, low_y],
        ]
    )


def test_box_on_the_path_is_passed_without_waiting_for_seconds_to_fail() -> None:
    rig = make_rig(box_mm(6000.0, 0.0, 200.0))
    passing_ys = []

    rig.controller.go_to_goal("Far")
    for _ in range(round(LONG_DRIVE_LIMIT_S / TICK_S)):
        if Arrived in types(rig):
            break
        rig.tick()
        passing_ys.append(abs(rig.engine.true_pose().y_mm))

    assert types(rig) == [GoingTo, Arrived]
    # The 250 mm plan radius on 100 mm cells passes the box corner closer than the half width,
    # so the detour can take one more reroute. A wait for SecsToFail would still take longer.
    assert rig.elapsed_s < CLEAR_DRIVE_TO_FAR_S + RULES.seconds_to_fail_s
    # Half the box plus half the robot width: the robot went around, not through.
    assert max(passing_ys) > 200.0 + SPEC.footprint_width_mm / 2


def test_stalled_robot_is_still_stopped_by_the_follower_not_the_wall() -> None:
    rig = make_rig(phantom_wall_mm(6000.0))

    rig.controller.go_to_goal("Far")
    rig.run_for(30.0)

    assert rig.engine.true_pose().x_mm < 6000.0 - SPEC.footprint_length_mm / 2


def test_goal_seen_occupied_close_to_it_fails() -> None:
    # A wall 200 mm behind Near: the lasers see it within the goal radius of 250 mm.
    rig = make_rig(phantom_wall_mm(GOAL_NEAR.pose.x_mm + 200.0))

    rig.controller.go_to_goal("Near")
    rig.run_until(FailedGoingTo, LONG_DRIVE_LIMIT_S)

    failure = rig.listener.events[-1]
    assert failure == FailedGoingTo(failure.stamp_us, "Near", "goal occupied")


def test_blocked_goal_fault_fails_at_once() -> None:
    rig = make_rig()
    rig.controller.block_goal("Near")

    rig.controller.go_to_goal("Near")

    assert types(rig) == [GoingTo, FailedGoingTo]
    assert rig.listener.events[1].failure_reason == "goal blocked by fault"
    rig.controller.go_to_goal("Far")
    assert types(rig)[-1] is GoingTo


def test_block_goal_rejects_unknown_goal() -> None:
    rig = make_rig()

    with pytest.raises(KeyError):
        rig.controller.block_goal("Nowhere")


def test_fail_next_drive_fails_one_drive_only() -> None:
    rig = make_rig()
    rig.controller.fail_next_drive()

    rig.controller.go_to_goal("Near")
    rig.controller.go_to_goal("Near")

    failures = [e for e in rig.listener.events if isinstance(e, FailedGoingTo)]
    assert [f.failure_reason for f in failures] == ["drive failed by fault"]
    assert rig.controller.activity is RobotActivity.GOING_TO_GOAL


def test_estop_sequence() -> None:
    rig = make_rig()
    rig.controller.go_to_goal("Far")
    rig.run_for(4.0)
    speed_before = rig.engine.true_velocity().linear_mm_s
    assert speed_before > 0.0

    rig.controller.raise_estop(2.0)
    pressed_tick = rig.tick_count
    first, second = rig.listener.events[-2:]
    assert isinstance(first, EStopChanged)
    assert first.e_stop_state is EStopState.PRESSED
    assert isinstance(second, Interrupted)
    rig.run_until(Stopped, 0.1)
    rig.run_for(1.0)

    # 1.0 s into a 2.0 s hold: the body has stopped at the emergency rate and stays put.
    assert rig.engine.true_velocity().linear_mm_s == 0.0
    assert rig.controller.activity is RobotActivity.STOPPED
    rest_pose = rig.engine.true_pose()
    rig.run_for(2.0)

    released = rig.listener.events[-1]
    assert isinstance(released, EStopChanged)
    assert released.e_stop_state is EStopState.RELEASED
    assert rig.engine.true_pose().distance_to(rest_pose) < 1.0
    held_s = (rig.tick_count - pressed_tick) * TICK_S
    assert held_s >= 2.0
    assert Stopping not in types(rig)


def test_estop_release_comes_after_the_hold_time() -> None:
    rig = make_rig()

    rig.controller.raise_estop(1.0)
    rig.run_for(0.8)
    assert rig.listener.events[-1].e_stop_state is EStopState.PRESSED
    rig.run_for(0.3)

    assert rig.listener.events[-1].e_stop_state is EStopState.RELEASED


def test_estop_rejects_non_positive_hold() -> None:
    rig = make_rig()

    with pytest.raises(ValueError, match="hold_s"):
        rig.controller.raise_estop(0.0)


def test_second_estop_extends_the_hold() -> None:
    rig = make_rig()
    rig.controller.raise_estop(1.0)
    rig.run_for(0.5)

    rig.controller.raise_estop(2.0)
    rig.run_for(1.5)

    pressed = [
        e
        for e in rig.listener.events
        if isinstance(e, EStopChanged) and e.e_stop_state is EStopState.PRESSED
    ]
    assert len(pressed) == 1
    assert rig.listener.events[-1].e_stop_state is EStopState.PRESSED
    rig.run_for(0.6)
    assert rig.listener.events[-1].e_stop_state is EStopState.RELEASED


def test_goto_while_estopped_fails() -> None:
    rig = make_rig()
    rig.controller.raise_estop(5.0)

    rig.controller.go_to_goal("Near")

    assert rig.listener.events[-1].failure_reason == "e-stop pressed"


def test_drive_velocity_is_ignored_while_estopped() -> None:
    rig = make_rig()
    rig.controller.raise_estop(5.0)

    rig.controller.drive_velocity(Twist(300.0, 0.0))
    rig.run_for(1.0)

    assert rig.controller.activity is not RobotActivity.DRIVING
    assert rig.engine.true_pose().distance_to(START) < 1.0


def test_drive_velocity_moves_and_then_expires() -> None:
    rig = make_rig()

    for _ in range(10):
        rig.controller.drive_velocity(Twist(300.0, 0.0))
        rig.tick()

    assert rig.controller.activity is RobotActivity.DRIVING
    assert rig.engine.true_pose().x_mm > START.x_mm
    rig.run_for(2.0)
    assert rig.controller.activity is RobotActivity.IDLE


def test_drive_velocity_interrupts_a_goto() -> None:
    rig = make_rig()
    rig.controller.go_to_goal("Far")

    rig.controller.drive_velocity(Twist(100.0, 0.0))

    assert types(rig) == [GoingTo, Interrupted]


def test_dock_without_a_handler_fails_loudly() -> None:
    rig = make_rig()

    with pytest.raises(RuntimeError, match="no dock handler"):
        rig.controller.dock()


def test_undock_without_a_handler_fails_loudly() -> None:
    rig = make_rig()

    with pytest.raises(RuntimeError, match="no undock handler"):
        rig.controller.undock()


def test_patrol_once_visits_goals_in_order_then_finishes() -> None:
    rig = make_rig()

    rig.controller.patrol("All", PatrolMode.ONCE)
    rig.run_until(PatrolFinished, TRAVEL_LIMIT_S)

    assert types(rig) == [PatrolStarted, PatrolFinished]
    assert rig.listener.events[0].route_name == "All"
    assert rig.listener.events[0].patrol_mode is PatrolMode.ONCE
    final_pose = rig.engine.true_pose()
    assert final_pose.distance_to(GOAL_FAR.pose) <= RULES.arrival_position_tolerance_mm
    assert rig.controller.activity is RobotActivity.ARRIVED


def visit_log(rig: NavigationRig, duration_s: float) -> list[str]:
    """Goal names in the order the robot came within arrival tolerance of them."""
    visits: list[str] = []
    was_inside: str | None = None
    for _ in range(round(duration_s / TICK_S)):
        rig.tick()
        pose = rig.engine.true_pose()
        inside = next(
            (
                goal.name
                for goal in (GOAL_NEAR, GOAL_TURNED, GOAL_FAR)
                if pose.distance_to(goal.pose) <= RULES.arrival_position_tolerance_mm
            ),
            None,
        )
        if inside is not None and inside != was_inside:
            visits.append(inside)
        was_inside = inside
    return visits


def test_patrol_passes_every_goal_in_route_order() -> None:
    rig = make_rig()
    rig.controller.patrol("All", PatrolMode.ONCE)

    visits = visit_log(rig, 45.0)

    assert visits == list(ROUTE_ALL.goal_names)


def test_patrol_repeated_wraps_to_the_first_goal() -> None:
    rig = make_rig()
    rig.controller.patrol("All", PatrolMode.REPEATED)

    visits = visit_log(rig, 100.0)

    # The way back from Far to Near passes Turned, so only the second Near proves the wrap.
    assert visits[:3] == ["Near", "Turned", "Far"]
    assert visits.count("Near") >= 2
    assert PatrolFinished not in types(rig)
    assert rig.controller.activity is RobotActivity.PATROLLING


def test_patrol_goal_failure_ends_the_patrol_with_the_failure() -> None:
    rig = make_rig()
    rig.controller.block_goal("Turned")

    rig.controller.patrol("All", PatrolMode.ONCE)
    rig.run_until(FailedGoingTo, TRAVEL_LIMIT_S)

    failure = rig.listener.events[-1]
    assert failure == FailedGoingTo(failure.stamp_us, "Turned", "goal blocked by fault")
    assert PatrolFinished not in types(rig)


def test_no_fault_names_on_a_healthy_robot() -> None:
    assert make_rig().controller.active_fault_names() == ()


def test_blocked_goal_stays_active_after_a_refused_goto() -> None:
    # Nothing unblocks a goal, so the fault stays listed for the rest of the run.
    rig = make_rig()
    rig.controller.block_goal("Near")
    rig.controller.go_to_goal("Near")

    assert rig.controller.active_fault_names() == ("GoalBlocked:Near",)


def test_pending_drive_failure_is_active_until_a_drive_consumes_it() -> None:
    rig = make_rig()
    rig.controller.fail_next_drive()
    assert rig.controller.active_fault_names() == ("DriveFailurePending",)

    rig.controller.go_to_goal("Near")

    assert rig.controller.active_fault_names() == ()


def test_estop_is_active_only_during_its_hold() -> None:
    rig = make_rig()
    rig.controller.raise_estop(1.0)
    assert rig.controller.active_fault_names() == ("EStop",)

    rig.run_for(1.5)

    assert rig.controller.active_fault_names() == ()
