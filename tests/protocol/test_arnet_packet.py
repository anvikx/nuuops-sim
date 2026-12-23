"""ArNetworking frames and payload fields, checked against bytes captured from the robot."""

import struct

import pytest

from nuuops_sim.protocol import (
    ArnetPacket,
    ArnetPacketError,
    ArnetPayloadReader,
    ArnetPayloadWriter,
)

# The 43 byte server introduction of one robot connection. The keys and the salt are new for
# each connection, so they are not credentials.
INTRODUCTION_HEX = (
    "0f0c2b000200616c70686100681c864ad066a1b5423e745d653e7076644a5f6271586100364d545800fc65"
)
INTRODUCTION_COMMAND = 2
# One captured updateNumbers reply: 99.5 %, x -12877, y 9680, -37 deg, three speeds 0, 39 C.
UPDATE_NUMBERS_HEX = "e303b3cdffffd0250000dbff00000000000027"


def test_captured_frame_decodes_and_encodes_to_the_same_bytes() -> None:
    raw = bytes.fromhex(INTRODUCTION_HEX)

    packet = ArnetPacket.decode(raw)

    assert packet.command == INTRODUCTION_COMMAND
    assert packet.encode() == raw


def test_empty_packet_is_the_eight_byte_minimum() -> None:
    raw = ArnetPacket(5).encode()

    assert raw[:6] == bytes.fromhex("0f0c08000500")
    assert ArnetPacket.decode(raw) == ArnetPacket(5)


def test_wrong_checksum_is_refused() -> None:
    raw = bytearray.fromhex(INTRODUCTION_HEX)
    raw[-1] ^= 0x01

    with pytest.raises(ArnetPacketError, match="checksum"):
        ArnetPacket.decode(bytes(raw))


def test_one_changed_payload_byte_is_refused() -> None:
    raw = bytearray.fromhex(INTRODUCTION_HEX)
    raw[10] ^= 0x40

    with pytest.raises(ArnetPacketError, match="checksum"):
        ArnetPacket.decode(bytes(raw))


def test_wrong_sync_is_refused() -> None:
    raw = bytearray.fromhex(INTRODUCTION_HEX)
    raw[0] = 0xFA

    with pytest.raises(ArnetPacketError, match="sync"):
        ArnetPacket.decode(bytes(raw))


def test_length_that_differs_from_the_frame_is_refused() -> None:
    raw = bytes.fromhex(INTRODUCTION_HEX)

    with pytest.raises(ArnetPacketError, match="declares"):
        ArnetPacket.decode(raw + b"\x00")


def test_frame_below_the_minimum_is_refused() -> None:
    with pytest.raises(ArnetPacketError, match="minimum"):
        ArnetPacket.decode(bytes.fromhex("0f0c0700"))


def test_payload_that_cannot_fit_the_length_field_is_refused() -> None:
    with pytest.raises(ValueError, match="payload"):
        ArnetPacket(5, bytes(65528))


def test_command_outside_u16_is_refused() -> None:
    with pytest.raises(ValueError, match="command"):
        ArnetPacket(65536)


def test_writer_builds_the_captured_update_numbers_payload() -> None:
    writer = ArnetPayloadWriter()
    writer.i16(995)
    writer.i32(-12877)
    writer.i32(9680)
    writer.i16(-37)
    writer.i16(0)
    writer.i16(0)
    writer.i16(0)
    writer.i8(39)

    assert writer.to_bytes().hex() == UPDATE_NUMBERS_HEX


def test_reader_reads_the_captured_update_numbers_payload() -> None:
    reader = ArnetPayloadReader(bytes.fromhex(UPDATE_NUMBERS_HEX))

    numbers = [reader.i16(), reader.i32(), reader.i32(), reader.i16()]
    speeds = [reader.i16(), reader.i16(), reader.i16()]

    assert numbers == [995, -12877, 9680, -37]
    assert speeds == [0, 0, 0]
    assert reader.i8() == 39
    assert reader.remaining_byte_count == 0


def test_reader_reads_the_captured_introduction_fields() -> None:
    reader = ArnetPayloadReader(ArnetPacket.decode(bytes.fromhex(INTRODUCTION_HEX)).payload)

    assert reader.text() == "alpha"
    assert reader.u16() == 7272
    reader.u32()
    reader.u32()
    assert len(reader.text()) == 13
    assert reader.text() == "6MTX"
    assert reader.remaining_byte_count == 0


def test_text_and_unsigned_fields_round_trip() -> None:
    writer = ArnetPayloadWriter()
    writer.text("Laser_1Current")
    writer.u8(255)
    writer.u16(65535)
    writer.u32(4294967295)
    writer.text("")
    reader = ArnetPayloadReader(writer.to_bytes())

    fields = (reader.text(), reader.u8(), reader.u16(), reader.u32(), reader.text())

    assert fields == ("Laser_1Current", 255, 65535, 4294967295, "")


def test_text_with_a_nul_is_refused_because_the_reader_would_cut_it() -> None:
    with pytest.raises(ValueError, match="NUL"):
        ArnetPayloadWriter().text("a\x00b")


def test_number_outside_its_field_is_refused_and_not_wrapped() -> None:
    with pytest.raises(struct.error):
        ArnetPayloadWriter().i16(40000)


def test_number_past_the_end_of_the_payload_is_refused() -> None:
    reader = ArnetPayloadReader(b"\x01\x02\x03")

    with pytest.raises(ArnetPacketError, match="left"):
        reader.i32()


def test_text_without_its_nul_end_is_refused() -> None:
    with pytest.raises(ArnetPacketError, match="NUL"):
        ArnetPayloadReader(b"alpha").text()
