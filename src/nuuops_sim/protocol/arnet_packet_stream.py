import asyncio
import contextlib

from nuuops_sim.protocol.arnet_packet import (
    MAX_PACKET_BYTE_COUNT,
    MIN_PACKET_BYTE_COUNT,
    SYNC,
    ArnetPacket,
)
from nuuops_sim.protocol.arnet_packet_error import ArnetPacketError

# A client that reads nothing for this much output is dropped, so its buffer cannot grow
# without bound. One Laser_1 scan is about 4 KiB, so this holds about 25 s of scans.
MAX_WRITE_BUFFER_BYTES = 1024 * 1024

# Sync and length: enough to know how many bytes the frame has.
_PREFIX_BYTE_COUNT = 4


class ArnetPacketStream:
    """Reads and writes whole packets on one TCP connection.

    send is synchronous, so the tick can send without a wait for a slow client.
    """

    def __init__(
        self,
        stream_reader: asyncio.StreamReader,
        stream_writer: asyncio.StreamWriter,
        max_packet_byte_count: int = MAX_PACKET_BYTE_COUNT,
    ) -> None:
        self._stream_reader = stream_reader
        self._stream_writer = stream_writer
        self._max_packet_byte_count = max_packet_byte_count
        self._has_overflowed = False

    @property
    def has_overflowed(self) -> bool:
        return self._has_overflowed

    async def read_packet(self) -> ArnetPacket | None:
        """Returns the next packet, or None when the client closed, also in the middle of a frame.

        Raises ArnetPacketError for a frame that breaks the format. The length is checked
        before the body is read, so a bad length cannot make the sim wait for or hold 64 KiB.
        """
        try:
            prefix = await self._stream_reader.readexactly(_PREFIX_BYTE_COUNT)
            if prefix[: len(SYNC)] != SYNC:
                msg = f"bad sync bytes {prefix[: len(SYNC)].hex()}"
                raise ArnetPacketError(msg)

            byte_count = int.from_bytes(prefix[len(SYNC) :], "little")
            if not MIN_PACKET_BYTE_COUNT <= byte_count <= self._max_packet_byte_count:
                msg = f"frame length {byte_count} is out of bounds"
                raise ArnetPacketError(msg)

            body = await self._stream_reader.readexactly(byte_count - _PREFIX_BYTE_COUNT)
        except asyncio.IncompleteReadError:
            return None

        return ArnetPacket.decode(prefix + body)

    def send(self, packet: ArnetPacket) -> bool:
        """True when the packet went to the socket, False when the socket is already closing."""
        if self._stream_writer.is_closing():
            return False

        self._stream_writer.write(packet.encode())
        if self._stream_writer.transport.get_write_buffer_size() > MAX_WRITE_BUFFER_BYTES:
            self._has_overflowed = True
            # abort, not close: close would wait to flush a buffer the client never reads.
            self._stream_writer.transport.abort()
        return True

    def abort(self) -> None:
        """Drop the connection at once, with no flush. The client sees a reset."""
        self._stream_writer.transport.abort()

    async def close(self) -> None:
        self._stream_writer.close()
        # The peer may already be gone; closing must not raise into the server.
        with contextlib.suppress(ConnectionError):
            await self._stream_writer.wait_closed()
