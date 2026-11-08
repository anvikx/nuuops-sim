import asyncio

from nuuops_sim.protocol.line_too_long_error import LineTooLongError

DEFAULT_MAX_LINE_LENGTH_BYTES = 4096
READ_CHUNK_SIZE_BYTES = 1024
LINE_FEED = b"\n"
CARRIAGE_RETURN = b"\r"
# ARCL is ASCII. latin-1 maps every byte to one character, so a bad byte never raises and the
# parser answers it as an unknown command instead of the session dying on a decode error.
LINE_ENCODING = "latin-1"


class ArclLineReader:
    """Splits the TCP byte stream into lines, whatever the packet boundaries."""

    def __init__(
        self,
        stream_reader: asyncio.StreamReader,
        max_line_length_bytes: int = DEFAULT_MAX_LINE_LENGTH_BYTES,
    ) -> None:
        self._stream_reader = stream_reader
        self._max_line_length_bytes = max_line_length_bytes
        self._pending_bytes = bytearray()

    async def read_line(self) -> str | None:
        """Next line without its line ending, or None when the client closed the stream.

        Raises LineTooLongError. The session closes then: guessing where the next line starts
        would run a command from the middle of a flood.
        """
        while True:
            line = self._take_line()
            if line is not None:
                return line

            if len(self._pending_bytes) > self._max_line_length_bytes:
                raise LineTooLongError
            chunk = await self._stream_reader.read(READ_CHUNK_SIZE_BYTES)
            if not chunk:
                return None
            self._pending_bytes.extend(chunk)

    def _take_line(self) -> str | None:
        end_index = self._pending_bytes.find(LINE_FEED)
        if end_index < 0:
            return None

        line_bytes = bytes(self._pending_bytes[:end_index])
        del self._pending_bytes[: end_index + 1]
        if len(line_bytes) > self._max_line_length_bytes:
            raise LineTooLongError
        return line_bytes.removesuffix(CARRIAGE_RETURN).decode(LINE_ENCODING)
