import asyncio
import logging
from http import HTTPStatus

from nuuops_sim.api.control_limits import ControlLimits
from nuuops_sim.api.control_router import ControlRouter, error_response
from nuuops_sim.api.http_request_error import HttpRequestError
from nuuops_sim.api.http_request_reader import HttpRequestReader
from nuuops_sim.api.http_response import HttpResponse

DEFAULT_CONTROL_HOST = "127.0.0.1"
_LOG = logging.getLogger(__name__)


class ControlApi:
    """HTTP/1.1 JSON control of a running sim, on the caller's event loop.

    There is no authentication: it can pause the run and inject faults, so bind it to
    loopback only. One request per connection (Connection: close). Every read is bounded
    by ControlLimits, and connections over the limit get 503.
    """

    def __init__(
        self,
        host: str,
        port: int,
        router: ControlRouter,
        limits: ControlLimits | None = None,
    ) -> None:
        self._host = host
        self._port = port
        self._router = router
        self._limits = limits or ControlLimits()
        self._reader = HttpRequestReader(self._limits)
        self._listener: asyncio.Server | None = None
        self._tasks: set[asyncio.Task[None]] = set()

    @property
    def bound_port(self) -> int:
        """The port actually listening. Differs from the requested one when that was 0."""
        if self._listener is None:
            msg = "control api is not started"
            raise RuntimeError(msg)
        return int(self._listener.sockets[0].getsockname()[1])

    async def start(self) -> None:
        self._listener = await asyncio.start_server(
            self._accept, self._host, self._port, limit=self._limits.max_line_bytes
        )

    async def stop(self) -> None:
        """Close the listener, then cancel open connections. Safe to call twice."""
        listener, self._listener = self._listener, None
        if listener is not None:
            listener.close()
        tasks = list(self._tasks)
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        if listener is not None:
            await listener.wait_closed()

    def _accept(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        task = asyncio.create_task(self._serve(reader, writer))
        # asyncio keeps only weak references to tasks, so the set keeps this one alive.
        self._tasks.add(task)
        task.add_done_callback(self._tasks.discard)

    async def _serve(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            response = await self._respond(reader)
            writer.write(response.to_bytes())
            await writer.drain()
        except OSError:
            _LOG.debug("control client left before the reply", exc_info=True)
        finally:
            writer.close()

    async def _respond(self, reader: asyncio.StreamReader) -> HttpResponse:
        try:
            request = await self._reader.read(reader)
            # The task itself is in the set already, so the limit counts the new connection.
            # The request is read first: closing a socket with unread bytes resets it, and the
            # client would lose the 503.
            if len(self._tasks) > self._limits.max_connections:
                return error_response(HTTPStatus.SERVICE_UNAVAILABLE, "too many connections")
            return self._router.handle(request)
        except HttpRequestError as error:
            return error_response(error.status, error.reason)
        except Exception:  # noqa: BLE001
            # A bug in a handler must not kill the sim or leak detail: log it, send a bare 500.
            _LOG.exception("control api handler failed")
            return error_response(HTTPStatus.INTERNAL_SERVER_ERROR, "internal error")
