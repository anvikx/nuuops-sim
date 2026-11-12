import pytest

from nuuops_sim.event import (
    Arrived,
    ArrivedAtPoint,
    DockingStateChanged,
    EStopChanged,
    FailedGoingTo,
    FailedGoingToPoint,
    GoingTo,
    GoingToPoint,
    Interrupted,
    NavigationEvent,
    PatrolFinished,
    PatrolStarted,
    Stopped,
    Stopping,
    TaskAccepted,
    TaskCompleted,
    TaskFailed,
    TaskStarted,
)
from nuuops_sim.model import DockingState, EStopState
from nuuops_sim.model.charge_state import ChargeState
from nuuops_sim.model.forced_docking_state import ForcedDockingState
from nuuops_sim.model.goal import Goal
from nuuops_sim.model.patrol_mode import PatrolMode
from nuuops_sim.model.pose import Pose
from nuuops_sim.model.route import Route
from nuuops_sim.protocol import ArclCommandParser, ArclLineFormatter, GotoCommand

STAMP_US = 0
POINT = Pose(x_mm=1500.0, y_mm=-250.0, heading_deg=90.0)


@pytest.fixture
def formatter() -> ArclLineFormatter:
    return ArclLineFormatter()


# Each wording below is what the NuuOps client matches, with the source line.
@pytest.mark.parametrize(
    ("event", "expected_line"),
    [
        # SimulatedRobotBridge.java:143, ArclMessageClassifier.java:42
        (GoingTo(STAMP_US, "Goal 3"), "Going to Goal 3"),
        # vault arcl_commands.md:298 (tested): x and y only, no heading
        (GoingToPoint(STAMP_US, POINT), "Going to point 1500 -250"),
        # SimulatedRobotBridge.java:162, ArclMessageClassifier.java:56-63
        (Arrived(STAMP_US, "Goal 3"), "Arrived at Goal 3"),
        # Source: SimulatedRobotBridge.java line 195
        (ArrivedAtPoint(STAMP_US, POINT), "Arrived at point 1500 -250 90"),
        # SimulatedRobotBridge.java:169; failure_reason has no place on the wire
        (FailedGoingTo(STAMP_US, "Goal 3", "no path"), "Error: Failed going to goal Goal 3"),
        # vault arcl_commands.md:303 (tested): unreachable gotoPoint, no target in the line
        (FailedGoingToPoint(STAMP_US, POINT, "no path"), "Error: Cannot find path"),
        # ArclResponseParser.java:278, ArclMessageClassifier.java:25-27
        (Interrupted(STAMP_US, GoingTo(STAMP_US, "Goal 3")), "Interrupted: Going to Goal 3"),
        (
            Interrupted(STAMP_US, GoingToPoint(STAMP_US, POINT)),
            "Interrupted: Going to point 1500 -250",
        ),
        (
            Interrupted(STAMP_US, PatrolStarted(STAMP_US, "Loop", PatrolMode.REPEATED)),
            "Interrupted: Patrolling route Loop",
        ),
        # vault arcl_commands.md:273
        (
            Interrupted(STAMP_US, PatrolStarted(STAMP_US, "Loop", PatrolMode.ONCE)),
            "Interrupted: Patrolling route Loop once",
        ),
        # ArclMessageClassifier.java:33-39 (exact match, ignoring case)
        (Stopping(STAMP_US), "Stopping"),
        (Stopped(STAMP_US), "Stopped"),
        # SimulatedRobotBridge.java:209, ArclResponseParser.java:290-293
        # vault arcl_commands.md:230 (patrol) and :252 (patrolOnce)
        (PatrolStarted(STAMP_US, "Loop", PatrolMode.REPEATED), "Patrolling route Loop"),
        (PatrolStarted(STAMP_US, "Loop", PatrolMode.ONCE), "Patrolling route Loop once"),
        # SimulatedRobotBridge.java:215, ArclMessageClassifier.java:21-23
        (PatrolFinished(STAMP_US, "Loop"), "Finished patrolling route Loop"),
        # ArclResponseParser.java:29 and :254-257
        (
            DockingStateChanged(
                STAMP_US, DockingState.DOCKED, ForcedDockingState.UNFORCED, ChargeState.FLOAT
            ),
            "DockingState: Docked ForcedState: Unforced ChargeState: Float",
        ),
        # vault arcl_commands.md:728: the real robot prints "Not", not "NotCharging"
        (
            DockingStateChanged(
                STAMP_US,
                DockingState.UNDOCKED,
                ForcedDockingState.UNFORCED,
                ChargeState.NOT_CHARGING,
            ),
            "DockingState: Undocked ForcedState: Unforced ChargeState: Not",
        ),
        (
            DockingStateChanged(
                STAMP_US, DockingState.DOCKING, ForcedDockingState.FORCED, ChargeState.BULK
            ),
            "DockingState: Docking ForcedState: Forced ChargeState: Bulk",
        ),
        (
            DockingStateChanged(
                STAMP_US,
                DockingState.UNDOCKING,
                ForcedDockingState.UNFORCED,
                ChargeState.OVERCHARGE,
            ),
            "DockingState: Undocking ForcedState: Unforced ChargeState: Overcharge",
        ),
        # ArclResponseParser.java:123-142 (queryMotors wording)
        (EStopChanged(STAMP_US, EStopState.PRESSED), "EStop pressed"),
        (
            EStopChanged(STAMP_US, EStopState.RELEASED),
            "EStop relieved but motors still disabled",
        ),
    ],
)
def test_event_line(formatter, event: NavigationEvent, expected_line: str) -> None:
    assert formatter.format_event(event) == expected_line


def test_point_coordinates_are_rounded_not_truncated(formatter) -> None:
    event = GoingToPoint(STAMP_US, Pose(x_mm=99.9, y_mm=-0.4, heading_deg=-179.6))

    assert formatter.format_event(event) == "Going to point 100 0"


@pytest.mark.parametrize(
    ("docking_state", "forced_state", "charge_state"),
    [
        (DockingState.DOCKED, ForcedDockingState.UNFORCED, ChargeState.CHARGING),
        (DockingState.DOCKED, ForcedDockingState.NONE, ChargeState.FLOAT),
    ],
)
def test_docking_value_without_wire_word_is_rejected(
    formatter, docking_state, forced_state, charge_state
) -> None:
    # The real robot has no word for these; printing a made up one would mislead the client.
    event = DockingStateChanged(STAMP_US, docking_state, forced_state, charge_state)

    with pytest.raises(ValueError, match="wire word"):
        formatter.format_event(event)


def test_goal_list_ends_with_terminator(formatter) -> None:
    goals = [Goal("Goal 3", POINT), Goal("Dock", POINT)]

    # ArclResponseParser.java:86-91, ArclCommand.java:55
    assert formatter.goal_list(goals) == ["Goal: Goal 3", "Goal: Dock", "End of goals"]


def test_empty_goal_list_is_only_the_terminator(formatter) -> None:
    assert formatter.goal_list([]) == ["End of goals"]


def test_route_list_ends_with_terminator(formatter) -> None:
    # vault arcl_commands.md:623-633: a "Routes" header line comes first
    assert formatter.route_list([Route("Loop", ("A", "B"))]) == [
        "Routes",
        "Route: Loop",
        "End of routes",
    ]


def test_unknown_command_reply(formatter) -> None:
    # vault arcl_commands.md:53: the reply is the bare words
    assert formatter.unknown_command() == "Unknown command"


def test_command_error_reply(formatter) -> None:
    # Prefix from ArclConnectionTest.java:207; the reason text is unconfirmed.
    assert formatter.command_error("goal name missing") == (
        "CommandErrorDescription: goal name missing"
    )


def test_goal_name_with_spaces_survives_the_parser_round_trip(formatter) -> None:
    command = ArclCommandParser().parse("goto Infront Of Dock")
    assert isinstance(command, GotoCommand)

    line = formatter.format_event(GoingTo(STAMP_US, command.goal_name))

    assert line == "Going to Infront Of Dock"


@pytest.mark.parametrize(
    ("event", "expected_line"),
    [
        # Omron expert, robot replies to doTask, 2026-11-11.
        (TaskAccepted(STAMP_US, "move 1000"), "Will do task move 1000"),
        (TaskStarted(STAMP_US, "move 1000"), "Doing task move 1000"),
        (TaskCompleted(STAMP_US, "move 1000"), "Completed doing task move 1000"),
        (
            Interrupted(STAMP_US, TaskStarted(STAMP_US, "move 1000")),
            "Interrupted: Doing task move 1000",
        ),
        # Assumed: no robot reply for a failed task is logged, the reason has no place.
        (TaskFailed(STAMP_US, "move 1000", "blocked"), "Failed doing task move 1000"),
    ],
)
def test_task_event_line(formatter, event: NavigationEvent, expected_line: str) -> None:
    assert formatter.format_event(event) == expected_line


def test_task_command_error_line(formatter) -> None:
    assert formatter.task_command_error("doTask zz") == "CommandError: doTask zz"
