from enum import Enum


class ManualPlacementOutcome(Enum):
    PLACED = "placed"
    ALREADY_PLACED = "already_placed"
    BLOCKED = "blocked"
