from enum import Enum


class DrivePhase(Enum):
    FOLLOWING = "following"
    # Inside the position tolerance: only the heading is left.
    ALIGNING = "aligning"
