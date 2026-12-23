"""Packet framing on a byte stream: TCP gives no packet borders, so the stream must find them."""

import asyncio
from unittest.mock import MagicMock

import pytest
from arcl_rig import run_scenario

from nuuops_sim.protocol import ArnetPacket, ArnetPacketError, ArnetPacketStream
from nuuops_sim.protocol.arnet_packet_stream import MAX_WRITE_BUFFER_BYTES

SCAN = ArnetPacket(1255, bytes(range(40)))
NUMBERS = ArnetPacket(457, b"\x01\x02\x03")


def _stream_fed_with(*chunks: bytes, has_eof: bool = True) -> ArnetPacketStream:
    stream_reader = asyncio.StreamReader()
    for chunk in chunks:
        stream_reader.feed_data(chunk)
    if has_eof:
        stream_reader.feed_eof()
    return ArnetPacketStream(stream_reader, MagicMock())


def _stream_with_buffered_bytes(buffered_byte_count: int) -> tuple[ArnetPacketStream, MagicMock]:
    stream_writer = MagicMock()
    stream_writer.is_closing.return_value = False
    stream_writer.transport.get_write_buffer_size.return_value = buffered_byte_count
    return ArnetPacketStream(MagicMock(), stream_writer), stream_writer


def test_two_packets_in_one_chunk_are_read_one_by_one() -> None:
    async def scenario() -> None:
        stream = _stream_fed_with(SCAN.encode() + NUMBERS.encode())

        assert await stream.read_packet() == SCAN
        assert await stream.read_packet() == NUMBERS
        assert await stream.read_packet() is None

    run_scenario(scenario)


def test_one_packet_split_over_three_chunks_is_read_whole() -> None:
    async def scenario() -> None:
        raw = SCAN.encode()
        stream = _stream_fed_with(raw[:3], raw[3:17], raw[17:])

        assert await stream.read_packet() == SCAN

    run_scenario(scenario)


def test_end_of_stream_in_the_middle_of_a_packet_reads_as_closed() -> None:
    async def scenario() -> None:
        stream = _stream_fed_with(SCAN.encode()[:20])

        assert await stream.read_packet() is None

    run_scenario(scenario)


def test_length_above_the_bound_is_refused_before_the_body_arrives() -> None:
    async def scenario() -> None:
        stream_reader = asyncio.StreamReader()
        stream_reader.feed_data(bytes.fromhex("0f0c") + (4096).to_bytes(2, "little"))
        stream = ArnetPacketStream(stream_reader, MagicMock(), max_packet_byte_count=1024)

        # No more bytes and no end of stream: a wait for the body would time out here.
        with pytest.raises(ArnetPacketError, match="bounds"):
            await stream.read_packet()

    run_scenario(scenario)


def test_length_below_the_minimum_is_refused() -> None:
    async def scenario() -> None:
        stream = _stream_fed_with(bytes.fromhex("0f0c0700"), has_eof=False)

        with pytest.raises(ArnetPacketError, match="bounds"):
            await stream.read_packet()

    run_scenario(scenario)


def test_bytes_that_do_not_start_with_the_sync_are_refused() -> None:
    async def scenario() -> None:
        stream = _stream_fed_with(b"GET / HTTP/1.1\r\n", has_eof=False)

        with pytest.raises(ArnetPacketError, match="sync"):
            await stream.read_packet()

    run_scenario(scenario)


def test_send_writes_the_encoded_packet() -> None:
    stream, stream_writer = _stream_with_buffered_bytes(0)

    assert stream.send(SCAN)

    stream_writer.write.assert_called_once_with(SCAN.encode())
    assert not stream.has_overflowed


def test_client_that_does_not_read_is_dropped_at_the_buffer_limit() -> None:
    stream, stream_writer = _stream_with_buffered_bytes(MAX_WRITE_BUFFER_BYTES + 1)

    stream.send(SCAN)

    assert stream.has_overflowed
    stream_writer.transport.abort.assert_called_once()


def test_send_on_a_closing_socket_writes_nothing() -> None:
    stream, stream_writer = _stream_with_buffered_bytes(0)
    stream_writer.is_closing.return_value = True

    assert not stream.send(SCAN)

    stream_writer.write.assert_not_called()
