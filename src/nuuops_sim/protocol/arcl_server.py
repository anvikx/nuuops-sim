import asyncio
import logging
from collections.abc import Callable

from nuuops_sim.port.arcl_fault_target import ArclFaultTarget
from nuuops_sim.protocol import arcl_line_prefixes
from nuuops_sim.protocol.arcl_command_sink import ArclCommandSink
from nuuops_sim.protocol.arcl_line_listener import ArclLineListener
from nuuops_sim.protocol.arcl_outbox import ArclOutbox
from nuuops_sim.protocol.arcl_session import ArclSession
from nuuops_sim.protocol.arcl_session_end import ArclSessionEnd

DEFAULT_ARCL_PORT = 7171
_SESSION_ID_PREFIX = "arcl-"
_ERROR_REPLY_PREFIXES = (
    arcl_line_prefixes.UNKNOWN_COMMAND,
    arcl_line_prefixes.COMMAND_ERROR_DESCRIPTION,
    arcl_line_prefixes.COMMAND_ERROR,
)

_LOG = logging.getLogger(__name__)

SessionEndCallback = Callable[[str, ArclSessionEnd], None]


class ArclServer(ArclFaultTarget):
    """TCP listener. One ArclSession task per client, all on the caller's event loop.

    Event pushes and command replies wait in an outbox until flush, so they leave in virtual
    time and connection faults can act on them. The login prompt and command list are written at
    once: they happen outside the tick loop and must work before the first tick.
    """

    def __init__(
        self,
        host: str,
        port: int,
        password: str,
        command_sink: ArclCommandSink,
        on_session_end: SessionEndCallback | None = None,
    ) -> None:
        self._host = host
        self._port = port
        self._password = password
        self._command_sink = command_sink
        self._on_session_end = on_session_end
        self._listener: asyncio.Server | None = None
        self._sessions_by_id: dict[str, ArclSession] = {}
        # asyncio keeps only weak references to tasks, so a dropped task could be collected.
        self._tasks_by_session_id: dict[str, asyncio.Task[None]] = {}
        self._accepted_session_count = 0
        self._outbox = ArclOutbox()
        self._line_listeners: list[ArclLineListener] = []

    @property
    def bound_port(self) -> int:
        """The port actually listening. Differs from the requested one when that was 0."""
        if self._listener is None:
            msg = "server is not started"
            raise RuntimeError(msg)

        return int(self._listener.sockets[0].getsockname()[1])

    async def start(self) -> None:
        self._listener = await asyncio.start_server(self._accept, self._host, self._port)

    async def stop(self) -> None:
        """Close the listener, then every session. Safe to call twice."""
        listener, self._listener = self._listener, None
        if listener is not None:
            listener.close()

        tasks = list(self._tasks_by_session_id.values())
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)

        if listener is not None:
            await listener.wait_closed()

    def add_line_listener(self, listener: ArclLineListener) -> None:
        self._line_listeners.append(listener)

    def send_to(self, session_id: str, text: str) -> None:
        """Queue a reply for one session. It goes out at the next flush that finds it due."""
        self._outbox.enqueue(session_id, text)

    def has_logged_in_session(self) -> bool:
        return any(session.is_logged_in for session in self._sessions_by_id.values())

    def broadcast(self, text: str) -> None:
        """Queue a push for logged in sessions only. A client at the password prompt gets nothing.

        Each session gets its own copy, so a line fault counts copies, not pushes.
        """
        for session in self._sessions_by_id.values():
            if session.is_logged_in:
                self._outbox.enqueue(session.session_id, text)

    def flush(self, now_us: int) -> None:
        """Write every line due at now_us. A client that already left is normal: skip its lines."""
        for line in self._outbox.release_due(now_us):
            session = self._sessions_by_id.get(line.session_id)
            if session is None or not session.send_line(line.text):
                continue

            _LOG.log(_reply_log_level(line.text), "ARCL %s > %s", line.session_id, line.text)
            for listener in self._line_listeners:
                listener.on_line_sent(now_us, line.session_id, line.text)

    def drop_connection(self) -> None:
        """Abort every client socket. The listener stays open, so clients can log in again."""
        for session in list(self._sessions_by_id.values()):
            session.abort()

    def delay_output(self, delay_ms: int, duration_s: float) -> None:
        self._outbox.delay_output(delay_ms, duration_s)

    def drop_next_lines(self, count: int) -> None:
        self._outbox.drop_next_lines(count)

    def reorder_next_lines(self, count: int) -> None:
        self._outbox.reorder_next_lines(count)

    def _accept(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        self._accepted_session_count += 1
        session_id = f"{_SESSION_ID_PREFIX}{self._accepted_session_count}"
        session = ArclSession(session_id, self._password, reader, writer, self._command_sink)
        self._sessions_by_id[session_id] = session
        _LOG.info("ARCL %s connected", session_id)
        self._tasks_by_session_id[session_id] = asyncio.create_task(self._serve(session))

    async def _serve(self, session: ArclSession) -> None:
        try:
            session_end = await session.run()
        finally:
            self._sessions_by_id.pop(session.session_id, None)
            self._tasks_by_session_id.pop(session.session_id, None)

        _LOG.info("ARCL %s ended: %s", session.session_id, session_end.value)
        if self._on_session_end is not None:
            self._on_session_end(session.session_id, session_end)


def _reply_log_level(text: str) -> int:
    """A rejected command is a client bug, so it shows at the default level."""
    return logging.WARNING if text.startswith(_ERROR_REPLY_PREFIXES) else logging.DEBUG
