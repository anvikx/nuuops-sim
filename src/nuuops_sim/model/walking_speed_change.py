from enum import Enum


class WalkingSpeedChange(Enum):
    """One step down or up in the speed of the key-walked person."""

    SLOWER = "slower"
    FASTER = "faster"
