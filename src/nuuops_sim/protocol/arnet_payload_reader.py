import struct

from nuuops_sim.protocol.arnet_packet_error import ArnetPacketError

_TEXT_END = b"\x00"


class ArnetPayloadReader:
    """Reads a packet payload field by field. A field past the end raises ArnetPacketError."""

    def __init__(self, payload: bytes) -> None:
        self._payload = payload
        self._offset = 0

    @property
    def remaining_byte_count(self) -> int:
        return len(self._payload) - self._offset

    def u8(self) -> int:
        return self._number("<B")

    def i8(self) -> int:
        return self._number("<b")

    def u16(self) -> int:
        return self._number("<H")

    def i16(self) -> int:
        return self._number("<h")

    def u32(self) -> int:
        return self._number("<I")

    def i32(self) -> int:
        return self._number("<i")

    def text(self) -> str:
        end = self._payload.find(_TEXT_END, self._offset)
        if end < 0:
            msg = f"text at byte {self._offset} has no NUL end"
            raise ArnetPacketError(msg)

        text = self._payload[self._offset : end].decode("ascii", "replace")
        self._offset = end + len(_TEXT_END)
        return text

    def raw(self, byte_count: int) -> bytes:
        if byte_count > self.remaining_byte_count:
            msg = (
                f"{byte_count} bytes asked at byte {self._offset}, {self.remaining_byte_count} left"
            )
            raise ArnetPacketError(msg)

        raw_bytes = self._payload[self._offset : self._offset + byte_count]
        self._offset += byte_count
        return raw_bytes

    def _number(self, number_format: str) -> int:
        (number,) = struct.unpack(number_format, self.raw(struct.calcsize(number_format)))
        return int(number)
