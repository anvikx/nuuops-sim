import asyncio
from http import HTTPStatus
from urllib.parse import parse_qs, urlsplit

from nuuops_sim.api.control_limits import ControlLimits
from nuuops_sim.api.http_request import HttpRequest
from nuuops_sim.api.http_request_error import HttpRequestError

_REQUEST_LINE_PARTS = 3
_HTTP_VERSION_PREFIX = "HTTP/1."
_CONTENT_LENGTH = "content-length"
_TRANSFER_ENCODING = "transfer-encoding"
_END_OF_HEADERS_LINES = (b"\r\n", b"\n")


class HttpRequestReader:
    """Reads one HTTP/1.1 request from a stream under the limits. Raises HttpRequestError.

    The stream must be opened with limit=max_line_bytes, so an endless line fails at once
    instead of filling memory.
    """

    def __init__(self, limits: ControlLimits) -> None:
        self._limits = limits

    async def read(self, reader: asyncio.StreamReader) -> HttpRequest:
        try:
            async with asyncio.timeout(self._limits.read_timeout_s):
                return await self._read_request(reader)
        except TimeoutError as error:
            raise HttpRequestError(HTTPStatus.REQUEST_TIMEOUT, "request timed out") from error
        except asyncio.IncompleteReadError as error:
            raise HttpRequestError(HTTPStatus.BAD_REQUEST, "request ended early") from error

    async def _read_request(self, reader: asyncio.StreamReader) -> HttpRequest:
        method, target = self._parse_request_line(await self._read_line(reader))
        headers = await self._read_headers(reader)
        body = await self._read_body(reader, headers)
        url = urlsplit(target)
        return HttpRequest(method, url.path, parse_qs(url.query), body)

    async def _read_line(self, reader: asyncio.StreamReader) -> bytes:
        try:
            line = await reader.readline()
        except ValueError as error:
            # StreamReader raises ValueError when a line passes its limit.
            raise HttpRequestError(
                HTTPStatus.REQUEST_HEADER_FIELDS_TOO_LARGE, "line too long"
            ) from error
        if not line.endswith(b"\n"):
            raise HttpRequestError(HTTPStatus.BAD_REQUEST, "request ended early")
        return line

    def _parse_request_line(self, line: bytes) -> tuple[str, str]:
        parts = line.decode("latin-1").split()
        is_valid = len(parts) == _REQUEST_LINE_PARTS and parts[2].startswith(_HTTP_VERSION_PREFIX)
        if not is_valid:
            raise HttpRequestError(HTTPStatus.BAD_REQUEST, "bad request line")
        return parts[0], parts[1]

    async def _read_headers(self, reader: asyncio.StreamReader) -> dict[str, str]:
        headers: dict[str, str] = {}
        while True:
            line = await self._read_line(reader)
            if line in _END_OF_HEADERS_LINES:
                return headers
            if len(headers) >= self._limits.max_header_count:
                raise HttpRequestError(
                    HTTPStatus.REQUEST_HEADER_FIELDS_TOO_LARGE, "too many headers"
                )
            name, separator, value = line.decode("latin-1").partition(":")
            if not separator:
                raise HttpRequestError(HTTPStatus.BAD_REQUEST, "bad header line")
            headers[name.strip().lower()] = value.strip()

    async def _read_body(self, reader: asyncio.StreamReader, headers: dict[str, str]) -> bytes:
        if _TRANSFER_ENCODING in headers:
            raise HttpRequestError(HTTPStatus.BAD_REQUEST, "transfer-encoding is not supported")
        length = self._content_length(headers)
        if length > self._limits.max_body_bytes:
            raise HttpRequestError(HTTPStatus.CONTENT_TOO_LARGE, "body too large")
        return await reader.readexactly(length)

    def _content_length(self, headers: dict[str, str]) -> int:
        text = headers.get(_CONTENT_LENGTH, "0")
        if not text.isdigit():
            raise HttpRequestError(HTTPStatus.BAD_REQUEST, "bad content-length")
        return int(text)
