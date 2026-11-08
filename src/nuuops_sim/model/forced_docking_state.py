from enum import StrEnum


class ForcedDockingState(StrEnum):
    """Values of the ARCL ForcedState field."""

    NONE = "none"
    UNFORCED = "unforced"
    FORCED = "forced"
