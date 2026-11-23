"""doTask move, setHeading and deltaHeading, driven by the controller in the tick loop order.

Robot behaviour from the Omron expert, task list and replies read on 2026-11-11.
"""

import math

from corridor_scene import CORRIDOR_HALF_WIDTH_MM, CORRIDOR_START_X_MM, START, phantom_wall_mm
from navigation_rig import RULES, TASK_FRONT_CLEARANCE_MM, NavigationRig
from test_navigation_controller import SPEC, make_rig, types

from nuuops_sim.event import (
    EStopChanged,
    GoingTo,
    Interrupted,
    Stopped,
    Stopping,
    TaskAccepted,
    TaskCompleted,
    TaskFailed,
    TaskStarted,
)
from nuuops_sim.model import (
    DeltaHeadingTask,
    MoveTask,
    Pose,
    RobotActivity,
    SetHeadingTask,
    wrap_deg,
)

TASK_LIMIT_S = 20.0
HALF_LENGTH_MM = SPEC.footprint_length_mm / 2
HALF_WIDTH_MM = SPEC.footprint_width_mm / 2
# Room behind START to the corridor end wall, less the clearance: 1452 mm.
REVERSE_ROOM_MM = START.x_mm - HALF_LENGTH_MM - CORRIDOR_START_X_MM - TASK_FRONT_CLEARANCE_MM
STARTED_TYPES = [TaskAccepted, TaskStarted]
END_ERROR_SEEDS = range(20)


def run_task(rig: NavigationRig, task) -> None:
    rig.controller.do_task(task)
    rig.run_until(TaskCompleted, TASK_LIMIT_S)


def test_move_drives_the_distance_straight_ahead() -> None:
    rig = make_rig()

    run_task(rig, MoveTask("move 1000", 1000))

    assert types(rig) == [*STARTED_TYPES, TaskCompleted]
    pose = rig.engine.true_pose()
    assert abs(pose.x_mm - (START.x_mm + 1000.0)) <= RULES.arrival_position_tolerance_mm
    assert abs(pose.y_mm - START.y_mm) <= RULES.arrival_position_tolerance_mm
    assert rig.controller.activity is RobotActivity.TASK_COMPLETED
    assert rig.controller.activity_target_name == "move 1000"


def test_move_holds_the_task_list_speed() -> None:
    rig = make_rig()
    rig.controller.do_task(MoveTask("move 3000", 3000))

    speeds_mm_s = []
    for _ in range(50):
        rig.tick()
        speeds_mm_s.append(rig.body.odometry().twist.linear_mm_s)

    assert max(speeds_mm_s) <= RULES.task_move_speed_mm_s + 1.0
    assert max(speeds_mm_s) >= RULES.task_move_speed_mm_s - 1.0


def test_reverse_move_backs_the_distance_straight_behind() -> None:
    rig = make_rig()

    run_task(rig, MoveTask("move -1000", -1000))

    assert types(rig) == [*STARTED_TYPES, TaskCompleted]
    pose = rig.engine.true_pose()
    assert abs(pose.x_mm - (START.x_mm - 1000.0)) <= RULES.arrival_position_tolerance_mm
    assert abs(pose.y_mm - START.y_mm) <= RULES.arrival_position_tolerance_mm
    assert abs(pose.heading_deg - START.heading_deg) < 1.0


def test_reverse_move_holds_the_task_reverse_speed() -> None:
    # The rig reverse speed is below the body reverse limit, so the body clamp cannot pass this.
    rig = make_rig()
    rig.controller.do_task(MoveTask("move -1400", -1400))

    speeds_mm_s = []
    for _ in range(50):
        rig.tick()
        speeds_mm_s.append(rig.body.odometry().twist.linear_mm_s)

    assert min(speeds_mm_s) >= -RULES.task_reverse_speed_mm_s - 1.0
    assert min(speeds_mm_s) <= -RULES.task_reverse_speed_mm_s + 1.0


def test_reverse_move_backs_away_from_an_obstacle_at_the_nose() -> None:
    # The lasers face forward. An obstacle ahead must not block a move away from it.
    rig = make_rig(phantom_wall_mm(START.x_mm + HALF_LENGTH_MM + TASK_FRONT_CLEARANCE_MM / 2))

    run_task(rig, MoveTask("move -500", -500))

    assert types(rig) == [*STARTED_TYPES, TaskCompleted]


def test_reverse_move_stops_short_of_the_map_wall_and_fails() -> None:
    rig = make_rig()
    rig.controller.do_task(MoveTask("move -3000", -3000))

    rig.run_until(TaskFailed, TASK_LIMIT_S)

    assert types(rig) == [*STARTED_TYPES, TaskFailed]
    rear_mm = rig.engine.true_pose().x_mm - HALF_LENGTH_MM
    assert rear_mm >= CORRIDOR_START_X_MM + TASK_FRONT_CLEARANCE_MM
    assert rig.controller.activity is RobotActivity.TASK_FAILED


def test_reverse_move_inside_the_room_completes() -> None:
    rig = make_rig()

    run_task(rig, MoveTask("move -1400", -1400))

    assert REVERSE_ROOM_MM > 1400.0
    assert types(rig) == [*STARTED_TYPES, TaskCompleted]


def _footprint_corners_mm(pose: Pose) -> list[tuple[float, float]]:
    heading_rad = math.radians(pose.heading_deg)
    cosine, sine = math.cos(heading_rad), math.sin(heading_rad)
    return [
        (
            pose.x_mm + ahead_mm * cosine - aside_mm * sine,
            pose.y_mm + ahead_mm * sine + aside_mm * cosine,
        )
        for ahead_mm in (-HALF_LENGTH_MM, HALF_LENGTH_MM)
        for aside_mm in (-HALF_WIDTH_MM, HALF_WIDTH_MM)
    ]


def test_reverse_move_at_a_slant_heading_stays_off_the_map_wall() -> None:
    # Facing 45 degrees, backing up runs into the long wall at y -1500 at a slant.
    rig = make_rig()
    run_task(rig, SetHeadingTask("setHeading 45", 45))
    rig.controller.do_task(MoveTask("move -5000", -5000))

    rig.run_until(TaskFailed, TASK_LIMIT_S)

    assert types(rig)[-1] is TaskFailed
    lowest_y_mm = min(y_mm for _x_mm, y_mm in _footprint_corners_mm(rig.engine.true_pose()))
    assert lowest_y_mm > -CORRIDOR_HALF_WIDTH_MM


def test_set_heading_turns_to_the_map_heading() -> None:
    rig = make_rig()

    run_task(rig, SetHeadingTask("setHeading 90", 90))

    assert types(rig) == [*STARTED_TYPES, TaskCompleted]
    pose = rig.engine.true_pose()
    assert abs(pose.heading_deg - 90.0) <= RULES.arrival_heading_tolerance_deg
    assert pose.distance_to(START) < 1.0


def _end_heading_error_deg(seed: int) -> float:
    rig = make_rig(seed=seed)
    run_task(rig, SetHeadingTask("setHeading 90", 90))
    return wrap_deg(rig.engine.true_pose().heading_deg - 90.0)


def test_turn_ends_at_a_random_heading_inside_the_tolerance() -> None:
    # A real robot does not stop on the exact heading. The error falls on both sides of the
    # target, not always at the near edge of the tolerance.
    tolerance_deg = RULES.arrival_heading_tolerance_deg
    errors_deg = [_end_heading_error_deg(seed) for seed in END_ERROR_SEEDS]

    assert all(abs(error_deg) <= tolerance_deg for error_deg in errors_deg)
    assert min(errors_deg) < -tolerance_deg / 2
    assert max(errors_deg) > tolerance_deg / 2


def test_same_seed_gives_the_same_end_heading() -> None:
    assert _end_heading_error_deg(3) == _end_heading_error_deg(3)


def test_delta_heading_turns_clockwise_for_a_negative_angle() -> None:
    rig = make_rig()

    run_task(rig, DeltaHeadingTask("deltaHeading -90", -90))

    assert abs(rig.engine.true_pose().heading_deg + 90.0) <= RULES.arrival_heading_tolerance_deg


def test_delta_heading_over_a_full_turn_turns_the_whole_angle() -> None:
    # The robot spins 450 degrees, not the 90 a wrapped heading error would give.
    rig = make_rig()

    run_task(rig, DeltaHeadingTask("deltaHeading 450", 450))

    assert types(rig)[-1] is TaskCompleted
    assert rig.elapsed_s >= 450.0 / RULES.max_turn_deg_s
    assert abs(rig.engine.true_pose().heading_deg - 90.0) <= RULES.arrival_heading_tolerance_deg


def test_blocked_move_fails_and_never_passes_the_obstacle() -> None:
    # Move does not go around an obstacle. It waits, then fails.
    wall_x_mm = START.x_mm + 2000.0
    rig = make_rig(phantom_wall_mm(wall_x_mm))
    rig.controller.do_task(MoveTask("move 5000", 5000))

    rig.run_until(TaskFailed, TASK_LIMIT_S)

    assert types(rig) == [*STARTED_TYPES, TaskFailed]
    front_mm = rig.engine.true_pose().x_mm + HALF_LENGTH_MM
    assert front_mm <= wall_x_mm - TASK_FRONT_CLEARANCE_MM
    assert rig.controller.activity is RobotActivity.TASK_FAILED


def test_blocked_move_waits_the_fail_time_before_it_fails() -> None:
    rig = make_rig(phantom_wall_mm(START.x_mm + HALF_LENGTH_MM + TASK_FRONT_CLEARANCE_MM))
    rig.controller.do_task(MoveTask("move 1000", 1000))

    rig.run_for(RULES.task_blocked_fail_s - 0.5)
    assert TaskFailed not in types(rig)

    rig.run_until(TaskFailed, 1.0)
    assert TaskFailed in types(rig)


def test_new_task_interrupts_the_running_task_without_a_stop() -> None:
    rig = make_rig()
    rig.controller.do_task(MoveTask("move 3000", 3000))
    rig.run_for(1.0)

    rig.controller.do_task(SetHeadingTask("setHeading 90", 90))

    assert types(rig) == [*STARTED_TYPES, Interrupted, *STARTED_TYPES]
    assert rig.listener.events[2] == Interrupted(rig.stamp_us, TaskStarted(0, "move 3000"))


def test_stop_interrupts_the_task() -> None:
    rig = make_rig()
    rig.controller.do_task(MoveTask("move 3000", 3000))
    rig.run_for(1.0)

    rig.controller.stop()
    rig.run_until(Stopped, TASK_LIMIT_S)

    assert types(rig) == [*STARTED_TYPES, Interrupted, Stopping, Stopped]


def test_goto_interrupts_the_task() -> None:
    rig = make_rig()
    rig.controller.do_task(DeltaHeadingTask("deltaHeading 360", 360))
    rig.run_for(0.5)

    rig.controller.go_to_goal("Near")

    assert types(rig) == [*STARTED_TYPES, Interrupted, GoingTo]


def test_task_fails_at_once_while_estopped() -> None:
    rig = make_rig()
    rig.controller.raise_estop(5.0)

    rig.controller.do_task(MoveTask("move 1000", 1000))

    assert types(rig) == [EStopChanged, *STARTED_TYPES, TaskFailed]
    assert rig.controller.activity is RobotActivity.TASK_FAILED


def test_estop_cuts_off_a_running_task() -> None:
    rig = make_rig()
    rig.controller.do_task(MoveTask("move 3000", 3000))
    rig.run_for(1.0)

    rig.controller.raise_estop(1.0)

    assert types(rig) == [*STARTED_TYPES, EStopChanged, Interrupted]
    assert rig.controller.activity is RobotActivity.STOPPED


def test_armed_drive_fault_fails_the_task() -> None:
    rig = make_rig()
    rig.controller.fail_next_drive()

    rig.controller.do_task(MoveTask("move 1000", 1000))
    rig.run_for(1.0)

    assert types(rig) == [*STARTED_TYPES, TaskFailed]
    assert rig.engine.true_pose().distance_to(START) < 1.0
