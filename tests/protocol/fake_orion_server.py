"""A tiny local HTTP server that records requests and answers with a scripted status."""

import asyncio
import functools
from collections.abc import AsyncIterator, Awaitable, Callable
from contextlib import asynccontextmanager
from dataclasses import dataclass, field

HANG_FOREVER = 0


@dataclass
class RecordedRequest:
    request_line: str
    headers: dict[str, str]
    body: bytes


@dataclass
class FakeOrionServer:
    port: int = 0
    statuses: list[int] = field(default_factory=lambda: [204])
    requests: list[RecordedRequest] = field(default_factory=list)
    release: asyncio.Event = field(default_factory=asyncio.Event)

    async def handle(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        head = await reader.readuntil(b"\r\n\r\n")
        lines = head.decode().split("\r\n")
        headers = dict(line.split(": ", 1) for line in lines[1:] if ": " in line)
        body = await reader.readexactly(int(headers.get("Content-Length", "0")))
        self.requests.append(RecordedRequest(lines[0], headers, body))
        status = self.statuses[min(len(self.requests), len(self.statuses)) - 1]
        if status == HANG_FOREVER:
            await self.release.wait()
            writer.close()
            return
        writer.write(
            f"HTTP/1.1 {status} X\r\nContent-Length: 0\r\nConnection: close\r\n\r\n".encode()
        )
        await writer.drain()
        writer.close()


@asynccontextmanager
async def running_fake_orion(statuses: list[int]) -> AsyncIterator[FakeOrionServer]:
    fake = FakeOrionServer(statuses=statuses)
    server = await asyncio.start_server(fake.handle, "127.0.0.1", 0)
    fake.port = server.sockets[0].getsockname()[1]
    try:
        yield fake
    finally:
        fake.release.set()
        server.close()
        await server.wait_closed()


def in_event_loop[**P](test: Callable[P, Awaitable[None]]) -> Callable[P, None]:
    """The repo has no pytest-asyncio, so each async test runs under asyncio.run."""

    @functools.wraps(test)
    def run(*args: P.args, **kwargs: P.kwargs) -> None:
        asyncio.run(test(*args, **kwargs))

    return run
