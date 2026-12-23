from dataclasses import dataclass

from nuuops_sim.protocol.arnet_packet_error import ArnetPacketError

SYNC = b"\x0f\x0c"
# Sync (2), length (2) and command (2) before the payload, the checksum (2) after it.
HEADER_BYTE_COUNT = 6
CHECKSUM_BYTE_COUNT = 2
MIN_PACKET_BYTE_COUNT = HEADER_BYTE_COUNT + CHECKSUM_BYTE_COUNT
# The length field is a u16 and counts the whole frame.
MAX_PACKET_BYTE_COUNT = 0xFFFF
MAX_PAYLOAD_BYTE_COUNT = MAX_PACKET_BYTE_COUNT - MIN_PACKET_BYTE_COUNT
MAX_COMMAND_NUMBER = 0xFFFF

_LENGTH_SLICE = slice(2, 4)
_COMMAND_SLICE = slice(4, 6)
_CHECKSUM_START_INDEX = 3
_U16_MASK = 0xFFFF


@dataclass(frozen=True, slots=True)
class ArnetPacket:
    """One ArNetworking frame: `0f 0c | length u16 LE | command u16 LE | payload | checksum`.

    The length counts the whole frame. The checksum is big endian, all other numbers are
    little endian.
    """

    command: int
    payload: bytes = b""

    def __post_init__(self) -> None:
        if not 0 <= self.command <= MAX_COMMAND_NUMBER:
            msg = f"command must be in [0, {MAX_COMMAND_NUMBER}], got {self.command}"
            raise ValueError(msg)
        if len(self.payload) > MAX_PAYLOAD_BYTE_COUNT:
            msg = f"payload must be at most {MAX_PAYLOAD_BYTE_COUNT} bytes, got {len(self.payload)}"
            raise ValueError(msg)

    def encode(self) -> bytes:
        byte_count = MIN_PACKET_BYTE_COUNT + len(self.payload)
        unsigned = (
            SYNC + byte_count.to_bytes(2, "little") + self.command.to_bytes(2, "little")
        ) + self.payload
        return unsigned + _checksum(unsigned).to_bytes(CHECKSUM_BYTE_COUNT, "big")

    @classmethod
    def decode(cls, raw: bytes) -> "ArnetPacket":
        """Reads one whole frame. Raises ArnetPacketError for a bad sync, length or checksum."""
        if len(raw) < MIN_PACKET_BYTE_COUNT:
            msg = f"frame has {len(raw)} bytes, the minimum is {MIN_PACKET_BYTE_COUNT}"
            raise ArnetPacketError(msg)
        if raw[: len(SYNC)] != SYNC:
            msg = f"bad sync bytes {raw[: len(SYNC)].hex()}"
            raise ArnetPacketError(msg)

        declared_byte_count = int.from_bytes(raw[_LENGTH_SLICE], "little")
        if declared_byte_count != len(raw):
            msg = f"frame declares {declared_byte_count} bytes, got {len(raw)}"
            raise ArnetPacketError(msg)

        unsigned = raw[:-CHECKSUM_BYTE_COUNT]
        sent_checksum = int.from_bytes(raw[-CHECKSUM_BYTE_COUNT:], "big")
        if sent_checksum != _checksum(unsigned):
            msg = f"bad checksum {sent_checksum:04x}"
            raise ArnetPacketError(msg)

        command = int.from_bytes(raw[_COMMAND_SLICE], "little")
        return cls(command, bytes(unsigned[HEADER_BYTE_COUNT:]))


def _checksum(unsigned: bytes) -> int:
    """Port of ArNetPacket::calcCheckSum over the frame without its checksum.

    It starts at byte 3, so each word is the high byte of one field and the low byte of the
    next. It adds big endian words and XORs a last single byte.
    """
    checksum = 0
    index = _CHECKSUM_START_INDEX
    bytes_left = len(unsigned) - 2
    while bytes_left > _CHECKSUM_START_INDEX:
        checksum = (checksum + ((unsigned[index] << 8) | unsigned[index + 1])) & _U16_MASK
        bytes_left -= 2
        index += 2
    if bytes_left > 0:
        checksum ^= unsigned[index]
    return checksum
