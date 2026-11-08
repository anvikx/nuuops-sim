from enum import StrEnum


class ValueSource(StrEnum):
    FROM_ROBOT = "from_robot"
    FROM_RECORD = "from_record"
    # Read from a ConfigParam line of the map file at load time.
    MAP = "map"
    # Chosen by the team because no robot source has it. A comment must say why.
    ASSUMED = "assumed"
    UNKNOWN = "unknown"
