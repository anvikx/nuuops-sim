from enum import StrEnum


class ChargeState(StrEnum):
    """Values of the ARCL ChargeState field."""

    NOT_CHARGING = "not_charging"
    CHARGING = "charging"
    BULK = "bulk"
    OVERCHARGE = "overcharge"
    FLOAT = "float"
