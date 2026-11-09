from collections.abc import Sequence

from nuuops_sim.config import ScheduledCommand
from nuuops_sim.protocol.arcl_command_parser import ArclCommandParser
from nuuops_sim.protocol.arcl_command_sink import ArclCommandSink
from nuuops_sim.scenario.virtual_time import US_PER_SECOND

SCRIPTED_SESSION_ID = "scripted"


class ScriptedCommandPlayer:
    """Sends the scenario's own ARCL lines at their virtual time, as if a client typed them.

    The line goes through the normal parser into the same sink a TCP session uses, so the
    command runs at tick step 3 like any other. Replies to SCRIPTED_SESSION_ID have no socket
    and ArclServer drops them at flush.
    """

    def __init__(
        self,
        commands: Sequence[ScheduledCommand],
        parser: ArclCommandParser,
        sink: ArclCommandSink,
    ) -> None:
        # sorted() is stable: commands with the same at_s keep their file order.
        self._pending = sorted(commands, key=lambda command: command.at_s)
        self._parser = parser
        self._sink = sink

    def play_due(self, now_us: int) -> None:
        while self._pending:
            command = self._pending[0]
            if round(command.at_s * US_PER_SECOND) > now_us:
                return
            self._pending.pop(0)
            self._sink.submit(SCRIPTED_SESSION_ID, self._parser.parse(command.line))
