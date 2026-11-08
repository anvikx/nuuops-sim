from enum import StrEnum


class EStopState(StrEnum):
    """Emergency stop button position."""

    PRESSED = "pressed"
    RELEASED = "released"
