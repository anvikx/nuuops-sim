from collections.abc import Callable

from nuuops_sim.event.going_to import GoingTo
from nuuops_sim.protocol.arcl_line_formatter import ArclLineFormatter
from nuuops_sim.scenario.scripted_command_player import SCRIPTED_SESSION_ID
from nuuops_sim.scenario.scripted_wire_tap import ScriptedWireTap

GOING_TO_STAGE = GoingTo(1_000, "Stage")


def _no_client() -> bool:
    return False


def _client_logged_in() -> bool:
    return True


class RecordingListener:
    def __init__(self) -> None:
        self.lines: list[tuple[int, str, str]] = []

    def on_line_sent(self, stamp_us: int, session_id: str, line: str) -> None:
        self.lines.append((stamp_us, session_id, line))


def _tap(listener: RecordingListener, has_logged_in_session: Callable[[], bool]) -> ScriptedWireTap:
    return ScriptedWireTap(ArclLineFormatter(), [listener], has_logged_in_session)


def test_shows_the_push_when_no_client_is_logged_in() -> None:
    listener = RecordingListener()

    _tap(listener, _no_client).on_navigation_event(GOING_TO_STAGE)

    assert listener.lines == [(1_000, SCRIPTED_SESSION_ID, "Going to Stage")]


def test_stays_quiet_while_a_client_is_logged_in() -> None:
    # The client gets the push through the server flush, which already shows it to the checks.
    # A second copy here would let a check that expects the line twice pass on one push.
    listener = RecordingListener()

    _tap(listener, _client_logged_in).on_navigation_event(GOING_TO_STAGE)

    assert listener.lines == []
