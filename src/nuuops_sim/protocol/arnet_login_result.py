from enum import StrEnum


class ArnetLoginResult(StrEnum):
    ACCEPTED = "accepted"
    BAD_LOGIN = "bad login"
    WRONG_PROTOCOL = "wrong protocol version"
    CLIENT_LEFT = "client left during login"
    TIMED_OUT = "login timed out"
