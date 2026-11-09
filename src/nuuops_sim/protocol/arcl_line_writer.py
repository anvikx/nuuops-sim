import asyncio
import contextlib

from nuuops_sim.protocol import arcl_line_prefixes

# A client that reads nothing for this much output is dropped, so its buffer cannot grow
# without bound. One status line is about 100 bytes, so this holds minutes of pushes.
MAX_WRITE_BUFFER_BYTES = 1024 * 1024


class ArclLineWriter:
    """Sends ARCL lines. send_line is synchronous so the tick can push without awaiting."""

    def __init__(self, stream_writer: asyncio.StreamWriter) -> None:
        self._stream_writer = stream_writer
        self._has_overflowed = False

    @property
    def has_overflowed(self) -> bool:
        return self._has_overflowed

    def send_line(self, text: str) -> bool:
        """True when the line went to the socket, False when the socket is already closing."""
        if self._stream_writer.is_closing():
            return False

        self._transmit(f"{text}{arcl_line_prefixes.LINE_ENDING}".encode("ascii", "replace"))
        return True

    def abort(self) -> None:
        """Reset the connection without flushing, as a cable pull would look to the client."""
        self._stream_writer.transport.abort()

    async def drain(self) -> None:
        await self._stream_writer.drain()

    async def close(self) -> None:
        self._stream_writer.close()
        # The peer may already be gone; closing must not raise into the server.
        with contextlib.suppress(ConnectionError):
            await self._stream_writer.wait_closed()

    def _transmit(self, payload: bytes) -> None:
        self._stream_writer.write(payload)
        if self._stream_writer.transport.get_write_buffer_size() > MAX_WRITE_BUFFER_BYTES:
            self._has_overflowed = True
            # abort, not close: close would wait to flush a buffer the client never reads.
            self._stream_writer.transport.abort()
