from enum import StrEnum


class PersonControl(StrEnum):
    """Who moves a person that is placed with a click in the sim window."""

    AUTOMATIC = "automatic"
    MANUAL = "manual"
