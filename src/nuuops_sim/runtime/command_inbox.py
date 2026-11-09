from nuuops_sim.protocol.arcl_command import ArclCommand
from nuuops_sim.protocol.arcl_command_sink import ArclCommandSink
from nuuops_sim.protocol.queued_arcl_command import QueuedArclCommand


class CommandInbox(ArclCommandSink):
    """Commands put during a tick wait for the next drain, which keeps ticks deterministic."""

    def __init__(self) -> None:
        self._queue: list[QueuedArclCommand] = []

    def submit(self, session_id: str, command: ArclCommand) -> None:
        self._queue.append(QueuedArclCommand(session_id, command))

    def drain(self) -> list[QueuedArclCommand]:
        drained = self._queue
        self._queue = []
        return drained
