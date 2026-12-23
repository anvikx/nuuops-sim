import logging
from collections import deque

from nuuops_sim.protocol.arnet_output_delay import ArnetOutputDelay
from nuuops_sim.protocol.arnet_packet import ArnetPacket
from nuuops_sim.protocol.arnet_packet_stream import ArnetPacketStream

# A client that asks faster than the delay lets replies leave must not grow the queue
# without bound. One scan packet is about 4 KiB, so this is about 4 MiB.
MAX_HELD_PACKET_COUNT = 1024

_LOG = logging.getLogger(__name__)


class ArnetOutbox:
    """The packets of one session on their way to the socket, in the order they were made.

    Without a delay a packet goes out at once. A delayed packet waits here, and each later
    packet waits behind it: one TCP connection cannot deliver out of order. The LD-90
    capture of 2026-12-22 shows this shape, a gap and then a burst of different scans.
    """

    def __init__(self, stream: ArnetPacketStream, delay: ArnetOutputDelay) -> None:
        self._stream = stream
        self._delay = delay
        self._held: deque[tuple[int, ArnetPacket]] = deque()
        self._last_due_us = 0

    @property
    def held_count(self) -> int:
        return len(self._held)

    def send(self, packet: ArnetPacket) -> None:
        """Send now, or hold until the delay has passed. Closes a client that fills the queue."""
        due_us = max(self._delay.due_us(), self._last_due_us)
        if not self._held and due_us <= self._delay.now_us:
            self._stream.send(packet)
            return

        if len(self._held) >= MAX_HELD_PACKET_COUNT:
            _LOG.warning("ArNetworking client closed, %d packets are held", len(self._held))
            self._held.clear()
            self._stream.abort()
            return

        self._last_due_us = due_us
        self._held.append((due_us, packet))

    def release_due(self) -> None:
        """Send the held packets whose delay has passed. Called once for each server step."""
        while self._held and self._held[0][0] <= self._delay.now_us:
            self._stream.send(self._held.popleft()[1])
