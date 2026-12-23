import struct

_TEXT_END = b"\x00"


class ArnetPayloadWriter:
    """Builds a packet payload: little endian numbers and NUL ended ASCII text.

    A number outside its field range raises struct.error, so a bad value never goes on the
    wire as a wrapped one.
    """

    def __init__(self) -> None:
        self._parts: list[bytes] = []

    def u8(self, number: int) -> None:
        self._parts.append(struct.pack("<B", number))

    def i8(self, number: int) -> None:
        self._parts.append(struct.pack("<b", number))

    def u16(self, number: int) -> None:
        self._parts.append(struct.pack("<H", number))

    def i16(self, number: int) -> None:
        self._parts.append(struct.pack("<h", number))

    def u32(self, number: int) -> None:
        self._parts.append(struct.pack("<I", number))

    def i32(self, number: int) -> None:
        self._parts.append(struct.pack("<i", number))

    def text(self, text: str) -> None:
        encoded = text.encode("ascii")
        if _TEXT_END in encoded:
            # The reader on the other side would end the text there and misread the rest.
            msg = "text must not contain a NUL character"
            raise ValueError(msg)
        self._parts.append(encoded + _TEXT_END)

    def raw(self, raw_bytes: bytes) -> None:
        self._parts.append(raw_bytes)

    def to_bytes(self) -> bytes:
        return b"".join(self._parts)
