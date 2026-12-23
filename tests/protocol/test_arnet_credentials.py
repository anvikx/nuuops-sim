"""The sim login: the digest rule of the protocol, and no password in any printed form."""

import hashlib

import pytest

from nuuops_sim.protocol import ArnetCredentials

SALT = "abcdefghijklm"
CREDENTIALS = ArnetCredentials("sim-user", "sim-secret")


def _digest(password: str, salt: str = SALT) -> bytes:
    return hashlib.md5(f"{salt}{password}".encode(), usedforsecurity=False).digest()


def test_right_name_and_digest_match() -> None:
    assert CREDENTIALS.matches("sim-user", SALT, _digest("sim-secret"))


def test_wrong_password_does_not_match() -> None:
    assert not CREDENTIALS.matches("sim-user", SALT, _digest("other"))


def test_wrong_username_does_not_match() -> None:
    assert not CREDENTIALS.matches("other", SALT, _digest("sim-secret"))


def test_digest_of_another_salt_does_not_match_so_a_replay_fails() -> None:
    assert not CREDENTIALS.matches("sim-user", SALT, _digest("sim-secret", "zyxwvutsrqpon"))


def test_non_ascii_username_from_a_client_does_not_raise() -> None:
    assert not CREDENTIALS.matches("s\ufffdm", SALT, _digest("sim-secret"))


def test_password_is_not_in_the_printed_form() -> None:
    assert "sim-secret" not in repr(CREDENTIALS)
    assert "sim-secret" not in str(CREDENTIALS)


@pytest.mark.parametrize(("username", "password"), [("", "sim-secret"), ("sim-user", "")])
def test_empty_name_or_password_is_refused(username: str, password: str) -> None:
    with pytest.raises(ValueError, match="empty"):
        ArnetCredentials(username, password)
