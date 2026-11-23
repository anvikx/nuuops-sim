import pytest

from nuuops_sim.model import DeltaHeadingTask, MoveTask, PatrolMode, Pose, SetHeadingTask
from nuuops_sim.protocol import (
    ArclCommandParser,
    DockCommand,
    DoTaskCommand,
    EmptyLineCommand,
    GetGoalsCommand,
    GetRoutesCommand,
    GotoCommand,
    GotoPointCommand,
    MalformedCommand,
    PatrolCommand,
    StatusCommand,
    StopCommand,
    TaskErrorCommand,
    UndockCommand,
    UnknownCommand,
)

# Formats come from NuuOps ArclCommand.java (withArgs, lines 106-123) and ArclBridge.java.


@pytest.fixture
def parser() -> ArclCommandParser:
    return ArclCommandParser()


@pytest.mark.parametrize(
    ("line", "expected_type"),
    [
        ("stop", StopCommand),
        ("dock", DockCommand),
        ("undock", UndockCommand),
        ("status", StatusCommand),
        ("getGoals", GetGoalsCommand),
        ("getRoutes", GetRoutesCommand),
    ],
)
def test_bare_command_keeps_original_text(parser, line, expected_type) -> None:
    assert parser.parse(line) == expected_type(line)


@pytest.mark.parametrize("line", ["STOP", "GetGoals", "gETrOUTES", "Status"])
def test_command_word_is_case_insensitive(parser, line) -> None:
    assert not isinstance(parser.parse(line), UnknownCommand)


def test_original_case_is_kept_for_interrupted_reply(parser) -> None:
    assert parser.parse("GoTo Lab Entrance").command_text == "GoTo Lab Entrance"


def test_goto_with_goal_name(parser) -> None:
    assert parser.parse("goto Home") == GotoCommand("goto Home", "Home")


def test_goto_goal_name_with_spaces_is_unquoted_rest_of_line(parser) -> None:
    # ArclCommandTest.java:41-43 expects "goto Infront Of Dock" with no quotes.
    command = parser.parse("goto Infront Of Dock")

    assert command == GotoCommand("goto Infront Of Dock", "Infront Of Dock")


def test_goto_without_goal_is_malformed(parser) -> None:
    assert parser.parse("goto") == MalformedCommand("goto", "goal name missing")


def test_goto_point_reads_x_y_heading(parser) -> None:
    # ArclCommandTest.java:35-37 expects "gotoPoint 1200 -450 90".
    command = parser.parse("gotoPoint 1200 -450 90")

    assert command == GotoPointCommand("gotoPoint 1200 -450 90", Pose(1200, -450, 90))


@pytest.mark.parametrize(
    "line",
    [
        "gotoPoint",
        "gotoPoint 1 2",
        "gotoPoint 1 2 3 4",
        "gotoPoint a 2 3",
        "gotoPoint 1 2 north",
        "gotoPoint nan 2 3",
        "gotoPoint 1 inf 3",
    ],
)
def test_goto_point_bad_arguments_are_malformed(parser, line) -> None:
    assert isinstance(parser.parse(line), MalformedCommand)


def test_patrol_once_with_quoted_route(parser) -> None:
    # ArclCommandTest.java:47-49 expects patrolOnce "Lab Loop" with quotes.
    command = parser.parse('patrolOnce "Lab Loop"')

    assert command == PatrolCommand('patrolOnce "Lab Loop"', "Lab Loop", PatrolMode.ONCE)


def test_patrol_repeated_with_plain_route(parser) -> None:
    assert parser.parse("patrol Loop") == PatrolCommand("patrol Loop", "Loop", PatrolMode.REPEATED)


@pytest.mark.parametrize("line", ["patrol", "patrolOnce", 'patrol ""'])
def test_patrol_without_route_is_malformed(parser, line) -> None:
    assert isinstance(parser.parse(line), MalformedCommand)


def test_bare_command_with_argument_is_malformed(parser) -> None:
    assert parser.parse("stop now") == MalformedCommand("stop now", "takes no arguments")


@pytest.mark.parametrize("word", ["queryFaults", "say", "queueShow", "bogus"])
def test_other_word_is_unknown(parser, word) -> None:
    assert parser.parse(f"{word} x") == UnknownCommand(f"{word} x")


def test_crlf_and_padding_are_trimmed(parser) -> None:
    assert parser.parse("  goto Home \r\n") == GotoCommand("goto Home", "Home")


@pytest.mark.parametrize("line", ["", "   ", "\r\n"])
def test_blank_line_is_empty_line(parser, line) -> None:
    assert parser.parse(line) == EmptyLineCommand("")


@pytest.mark.parametrize(
    ("line", "expected_task"),
    [
        ("doTask move 1000", MoveTask("move 1000", 1000)),
        # A negative distance backs up.
        ("doTask move -100", MoveTask("move -100", -100)),
        ("doTask setHeading -90", SetHeadingTask("setHeading -90", -90)),
        ("doTask deltaHeading 450", DeltaHeadingTask("deltaHeading 450", 450)),
        # Task names match without case, as the command words do.
        ("dotask DELTAHEADING -30", DeltaHeadingTask("DELTAHEADING -30", -30)),
    ],
)
def test_do_task_reads_the_task(parser, line, expected_task) -> None:
    assert parser.parse(line) == DoTaskCommand(line, expected_task)


def test_do_task_with_unknown_name_has_the_robot_reason(parser) -> None:
    # Omron expert, robot reply 2026-11-11: a name with a space splits at the space.
    line = 'doTask "Move: Segment"'

    assert parser.parse(line) == TaskErrorCommand(line, 'There was no task with name "Move:')


@pytest.mark.parametrize(
    "line",
    [
        "doTask",
        "doTask move",
        "doTask move 10 20",
        "doTask move ten",
        "doTask move 10.5",
        "doTask move 0",
        "doTask setHeading 181",
        "doTask setHeading -181",
    ],
)
def test_do_task_with_bad_argument_is_a_task_error(parser, line) -> None:
    assert isinstance(parser.parse(line), TaskErrorCommand)
