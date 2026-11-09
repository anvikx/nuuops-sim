import asyncio
import json
from urllib.parse import urlsplit

from nuuops_sim.protocol.fiware_connection import FiwareConnection
from nuuops_sim.protocol.ngsi_ld_request_error import NgsiLdRequestError

_STATUS_LINE_PARTS = 3
_MAX_REPLY_BYTES = 65_536
_ALREADY_EXISTS = 409
_FIRST_ERROR_STATUS = 300


class NgsiLdHttpClient:
    """Minimal HTTP/1.1 JSON client for Orion-LD on the sim's asyncio loop.

    A blocking urllib call would stall the tick loop and a thread would break the one loop rule,
    so this speaks the protocol over asyncio streams. One connection per request
    (Connection: close) keeps it stateless; at one write per 5 s the cost is irrelevant.
    Both waits are bounded: connect and the whole exchange.
    """

    def __init__(self, connection: FiwareConnection) -> None:
        self._connection = connection
        parts = urlsplit(connection.base_url)
        self._host = parts.hostname or "127.0.0.1"
        self._port = parts.port or 80
        self._path_prefix = parts.path.rstrip("/")

    async def post_json(self, path: str, body: object, *, is_conflict_ok: bool = False) -> int:
        """POST body as JSON. Returns the status. Raises NgsiLdRequestError on any failure.

        A 409 counts as success when is_conflict_ok is set (create of an entity that exists).
        """
        status = await self._exchange(path, json.dumps(body).encode())
        if status == _ALREADY_EXISTS and is_conflict_ok:
            return status
        if status >= _FIRST_ERROR_STATUS:
            msg = f"POST {path} returned {status}"
            raise NgsiLdRequestError(msg)
        return status

    async def _exchange(self, path: str, payload: bytes) -> int:
        try:
            async with asyncio.timeout(self._connection.connect_timeout_s):
                reader, writer = await asyncio.open_connection(self._host, self._port)
        except (OSError, TimeoutError) as error:
            msg = f"connect to {self._host}:{self._port} failed: {error!r}"
            raise NgsiLdRequestError(msg) from error
        try:
            async with asyncio.timeout(self._connection.read_timeout_s):
                writer.write(self._request_bytes(path, payload))
                await writer.drain()
                reply = await reader.read(_MAX_REPLY_BYTES)
        except (OSError, TimeoutError) as error:
            msg = f"POST {path} failed: {error!r}"
            raise NgsiLdRequestError(msg) from error
        finally:
            writer.close()
        return self._status_of(reply)

    def _request_bytes(self, path: str, payload: bytes) -> bytes:
        connection = self._connection
        lines = [
            f"POST {self._path_prefix}{path} HTTP/1.1",
            f"Host: {self._host}:{self._port}",
            "Content-Type: application/json",
            f"Content-Length: {len(payload)}",
            f"fiware-service: {connection.tenant_service}",
            f"fiware-servicepath: {connection.tenant_service_path}",
            f'Link: <{connection.context_url}>; rel="http://www.w3.org/ns/json-ld#context"; '
            'type="application/ld+json"',
            "Connection: close",
            "",
            "",
        ]
        return "\r\n".join(lines).encode() + payload

    @staticmethod
    def _status_of(reply: bytes) -> int:
        parts = reply.split(b"\r\n", 1)[0].split(maxsplit=2)
        if len(parts) < _STATUS_LINE_PARTS - 1 or not parts[1].isdigit():
            msg = f"bad HTTP status line: {reply[:40]!r}"
            raise NgsiLdRequestError(msg)
        return int(parts[1])
