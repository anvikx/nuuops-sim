from enum import StrEnum


class DockingState(StrEnum):
    """Values of the ARCL DockingState field."""

    UNDOCKED = "undocked"
    DOCKING = "docking"
    DOCKED = "docked"
    UNDOCKING = "undocking"
