import asyncio
import logging
from collections.abc import Sequence

from nuuops_sim.port.arnet_fault_target import ArnetFaultTarget
from nuuops_sim.protocol.arnet_catalog import LASER_CURRENT_SUFFIX, ArnetCatalog
from nuuops_sim.protocol.arnet_credentials import ArnetCredentials
from nuuops_sim.protocol.arnet_login import ArnetLogin
from nuuops_sim.protocol.arnet_outbox import ArnetOutbox
from nuuops_sim.protocol.arnet_output_delay import ArnetOutputDelay
from nuuops_sim.protocol.arnet_packet_stream import ArnetPacketStream
from nuuops_sim.protocol.arnet_request_handler import ArnetRequestHandler
from nuuops_sim.protocol.arnet_session import ArnetSession

MAX_SESSION_COUNT = 8
_SESSION_ID_PREFIX = "arnet-"

_LOG = logging.getLogger(__name__)


class ArnetServer(ArnetFaultTarget):
    """ArNetworking TCP listener. One ArnetSession task per client, on the caller's event loop.

    step sends the periodic replies after the sensors of a tick. It only writes to socket
    buffers, so a slow client cannot hold the tick; ArnetPacketStream drops such a client.
    """

    def __init__(
        self,
        host: str,
        port: int,
        credentials: ArnetCredentials,
        handlers: Sequence[ArnetRequestHandler],
        catalog: ArnetCatalog | None = None,
    ) -> None:
        self._host = host
        self._port = port
        self._credentials = credentials
        self._catalog = catalog or ArnetCatalog()
        self._handlers_by_command = _by_command(self._catalog, handlers)
        self._listener: asyncio.Server | None = None
        self._sessions_by_id: dict[str, ArnetSession] = {}
        # asyncio keeps only weak references to tasks, so a dropped task could be collected.
        self._tasks_by_session_id: dict[str, asyncio.Task[None]] = {}
        self._accepted_session_count = 0
        self._output_delay = ArnetOutputDelay()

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

    def step(self, dt_s: float) -> None:
        """Send the periodic replies that are due. Runs after the sensors of the tick."""
        self._output_delay.advance(dt_s)
        for session in list(self._sessions_by_id.values()):
            session.send_due(dt_s)

    def repeat_scan_reply(self, laser_name: str, count: int) -> None:
        request_name = f"{laser_name}{LASER_CURRENT_SUFFIX}"
        commands = [entry.number for entry in self._catalog.entries if entry.name == request_name]
        if not commands:
            msg = f"no scan request {request_name!r} is served"
            raise KeyError(msg)

        for session in self._sessions_by_id.values():
            session.repeat_replies(commands[0], count)

    def delay_output(self, delay_ms: int, duration_s: float) -> None:
        self._output_delay.start(delay_ms, duration_s)

    def _accept(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        if len(self._sessions_by_id) >= MAX_SESSION_COUNT:
            _LOG.warning("ArNetworking client refused, %d sessions are open", MAX_SESSION_COUNT)
            # abort, not close: nothing was sent, and no task is left to wait for the close.
            writer.transport.abort()
            return

        self._accepted_session_count += 1
        session_id = f"{_SESSION_ID_PREFIX}{self._accepted_session_count}"
        stream = ArnetPacketStream(reader, writer)
        session = ArnetSession(
            session_id,
            stream,
            ArnetOutbox(stream, self._output_delay),
            ArnetLogin(self._credentials, self.bound_port),
            self._catalog,
            self._handlers_by_command,
        )
        self._sessions_by_id[session_id] = session
        _LOG.info("ArNetworking %s connected", session_id)
        self._tasks_by_session_id[session_id] = asyncio.create_task(self._serve(session))

    async def _serve(self, session: ArnetSession) -> None:
        try:
            await session.run()
        finally:
            self._sessions_by_id.pop(session.session_id, None)
            self._tasks_by_session_id.pop(session.session_id, None)


def _by_command(
    catalog: ArnetCatalog, handlers: Sequence[ArnetRequestHandler]
) -> dict[int, ArnetRequestHandler]:
    """Fails at start when the catalog lists a request with no handler, or the reverse."""
    handlers_by_name = {handler.name: handler for handler in handlers}
    entry_names = {entry.name for entry in catalog.entries}
    if len(handlers_by_name) != len(handlers) or set(handlers_by_name) != entry_names:
        msg = (
            f"catalog requests {sorted(entry_names)} and handlers "
            f"{sorted(handler.name for handler in handlers)} do not match one to one"
        )
        raise ValueError(msg)
    return {entry.number: handlers_by_name[entry.name] for entry in catalog.entries}
