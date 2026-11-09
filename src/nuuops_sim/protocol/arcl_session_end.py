"""Why a session task ended."""

from enum import Enum


class ArclSessionEnd(Enum):
    CLIENT_DISCONNECTED = "client_disconnected"
    BAD_PASSWORD = "bad_password"  # noqa: S105 (enum label)
    LINE_TOO_LONG = "line_too_long"
    SLOW_CLIENT = "slow_client"
    CONNECTION_DROPPED = "connection_dropped"
