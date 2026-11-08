import asyncio
from collections.abc import Callable

from nuuops_sim.protocol.arcl_command_sink import ArclCommandSink
from nuuops_sim.protocol.arcl_session import ArclSession
from nuuops_sim.protocol.arcl_session_end import ArclSessionEnd

DEFAULT_ARCL_PORT = 7171
_SESSION_ID_PREFIX = "arcl-"

SessionEndCallback = Callable[[str, ArclSessionEnd], None]


class ArclServer:
    """TCP listener. One ArclSession task per client, all on the caller's event loop."""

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

    def send_to(self, session_id: str, text: str) -> None:
        """Reply to one session. A client that already left is normal, so the line is dropped."""
        session = self._sessions_by_id.get(session_id)
        if session is None:
            return

        session.send_line(text)

    def broadcast(self, text: str) -> None:
        """Push to logged in sessions only. A client at the password prompt gets nothing."""
        for session in list(self._sessions_by_id.values()):
            if session.is_logged_in:
                session.send_line(text)

    def _accept(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        self._accepted_session_count += 1
        session_id = f"{_SESSION_ID_PREFIX}{self._accepted_session_count}"
        session = ArclSession(session_id, self._password, reader, writer, self._command_sink)
        self._sessions_by_id[session_id] = session
        self._tasks_by_session_id[session_id] = asyncio.create_task(self._serve(session))

    async def _serve(self, session: ArclSession) -> None:
        try:
            session_end = await session.run()
        finally:
            self._sessions_by_id.pop(session.session_id, None)
            self._tasks_by_session_id.pop(session.session_id, None)

        if self._on_session_end is not None:
            self._on_session_end(session.session_id, session_end)
