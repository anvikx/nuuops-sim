"""The late packet fault: a held packet waits, and no later packet of the session passes it."""

from unittest.mock import MagicMock

from nuuops_sim.protocol import ArnetOutbox, ArnetOutputDelay, ArnetPacket, ArnetPacketStream
from nuuops_sim.protocol.arnet_outbox import MAX_HELD_PACKET_COUNT

TICK_S = 0.1
SCAN = 1255


def _outbox() -> tuple[ArnetOutbox, ArnetOutputDelay, MagicMock]:
    stream = MagicMock(spec=ArnetPacketStream)
    delay = ArnetOutputDelay()
    return ArnetOutbox(stream, delay), delay, stream


def _packet(index: int) -> ArnetPacket:
    return ArnetPacket(SCAN, index.to_bytes(1, "little"))


def _sent_indexes(stream: MagicMock) -> list[int]:
    return [call.args[0].payload[0] for call in stream.send.call_args_list]


def _sent_for_each_tick(
    outbox: ArnetOutbox, delay: ArnetOutputDelay, stream: MagicMock, tick_count: int
) -> list[list[int]]:
    """One new packet for each tick, as a scan subscription makes. Returns what left."""
    sent_by_tick = []
    for index in range(tick_count):
        already_sent_count = stream.send.call_count
        delay.advance(TICK_S)
        outbox.send(_packet(index))
        outbox.release_due()
        sent_by_tick.append(_sent_indexes(stream)[already_sent_count:])
    return sent_by_tick


def test_packet_goes_out_at_once_without_a_delay() -> None:
    outbox, _, stream = _outbox()

    outbox.send(_packet(7))

    assert _sent_indexes(stream) == [7]
    assert outbox.held_count == 0


def test_delay_gives_silence_and_then_a_burst_in_the_order_the_packets_were_made() -> None:
    # The shape in the LD-90 capture: a gap of up to 967 ms, then packets 0 to 2 ms apart.
    outbox, delay, stream = _outbox()
    delay.start(delay_ms=300, duration_s=0.3)

    sent_by_tick = _sent_for_each_tick(outbox, delay, stream, 6)

    # Packet 0 is made at 0.1 s and leaves at 0.4 s. Packets 1 and 2 are due at 0.5 s and
    # 0.6 s. Packets 3 to 5 are made after the window but wait behind packet 2.
    assert sent_by_tick == [[], [], [], [0], [1], [2, 3, 4, 5]]


def test_packet_made_after_the_window_does_not_pass_a_held_one() -> None:
    outbox, delay, stream = _outbox()
    delay.start(delay_ms=500, duration_s=0.1)

    sent_by_tick = _sent_for_each_tick(outbox, delay, stream, 7)

    assert sent_by_tick == [[], [], [], [], [], [0, 1, 2, 3, 4, 5], [6]]


def test_delay_below_one_tick_still_holds_the_packet_to_the_next_step() -> None:
    # Held packets leave only in a server step, so a delay is rounded up to whole ticks.
    outbox, delay, stream = _outbox()
    delay.start(delay_ms=50, duration_s=0.1)

    assert _sent_for_each_tick(outbox, delay, stream, 3) == [[], [0, 1], [2]]


def test_reply_to_a_request_between_two_steps_is_held_in_the_window() -> None:
    outbox, delay, stream = _outbox()
    delay.start(delay_ms=100, duration_s=1.0)

    outbox.send(_packet(1))
    assert _sent_indexes(stream) == []

    delay.advance(TICK_S)
    outbox.release_due()
    assert _sent_indexes(stream) == [1]


def test_packet_keeps_the_payload_it_had_when_it_was_made() -> None:
    outbox, delay, stream = _outbox()
    delay.start(delay_ms=200, duration_s=0.2)

    _sent_for_each_tick(outbox, delay, stream, 4)

    assert _sent_indexes(stream) == [0, 1, 2, 3]


def test_client_that_fills_the_hold_queue_is_dropped() -> None:
    outbox, delay, stream = _outbox()
    delay.start(delay_ms=1000, duration_s=1.0)

    for index in range(MAX_HELD_PACKET_COUNT):
        outbox.send(_packet(index % 256))
    stream.abort.assert_not_called()

    outbox.send(_packet(0))

    stream.abort.assert_called_once()
    assert outbox.held_count == 0
    stream.send.assert_not_called()
