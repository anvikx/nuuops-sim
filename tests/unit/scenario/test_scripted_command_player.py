from nuuops_sim.config import ScheduledCommand
from nuuops_sim.protocol.arcl_command import ArclCommand
from nuuops_sim.protocol.arcl_command_parser import ArclCommandParser
from nuuops_sim.scenario.scripted_command_player import SCRIPTED_SESSION_ID, ScriptedCommandPlayer

US = 1_000_000


class RecordingSink:
    def __init__(self) -> None:
        self.submitted: list[tuple[str, ArclCommand]] = []

    def submit(self, session_id: str, command: ArclCommand) -> None:
        self.submitted.append((session_id, command))


def _player(sink: RecordingSink, *commands: ScheduledCommand) -> ScriptedCommandPlayer:
    return ScriptedCommandPlayer(commands, ArclCommandParser(), sink)


def test_releases_each_command_once_when_due() -> None:
    sink = RecordingSink()
    player = _player(sink, ScheduledCommand(at_s=3, line="stop"))

    player.play_due(2 * US)
    assert sink.submitted == []

    player.play_due(3 * US)
    player.play_due(4 * US)
    assert [session for session, _ in sink.submitted] == [SCRIPTED_SESSION_ID]


def test_keeps_script_order_for_equal_times() -> None:
    sink = RecordingSink()
    player = _player(
        sink,
        ScheduledCommand(at_s=1, line="goto Stage"),
        ScheduledCommand(at_s=1, line="stop"),
    )

    player.play_due(US)

    expected = ArclCommandParser().parse("goto Stage")
    assert sink.submitted[0][1] == expected
    assert len(sink.submitted) == 2
