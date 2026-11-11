import pytest

from nuuops_sim.model import PatrolMode, Pose
from nuuops_sim.protocol import (
    ArclCommandParser,
    DockCommand,
    EmptyLineCommand,
    GetGoalsCommand,
    GetRoutesCommand,
    GotoCommand,
    GotoPointCommand,
    MalformedCommand,
    PatrolCommand,
    StatusCommand,
    StopCommand,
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
