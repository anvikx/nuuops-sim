import hashlib
import hmac
from dataclasses import dataclass, field

# The robot value is unknown. The client tools use an empty key by default.
SERVER_KEY = ""


@dataclass(frozen=True, slots=True)
class ArnetCredentials:
    """The one login the sim accepts on its ArNetworking port. Never robot credentials."""

    username: str
    # Not in repr, so a logged or printed object cannot leak it.
    password: str = field(repr=False)

    def __post_init__(self) -> None:
        if not self.username or not self.password:
            msg = "username and password must not be empty"
            raise ValueError(msg)

    def matches(self, username: str, salt: str, digest: bytes) -> bool:
        """True when the name is right and digest is MD5(server key + salt + password).

        Both parts are compared in constant time and both are always compared, so the time of
        the reply does not tell which part was wrong.
        """
        is_username_right = hmac.compare_digest(username.encode(), self.username.encode())
        is_digest_right = hmac.compare_digest(digest, self._digest(salt))
        return is_username_right and is_digest_right

    def _digest(self, salt: str) -> bytes:
        # MD5 is what the ArNetworking login defines. usedforsecurity=False only marks that
        # the choice is not ours; the salt is new for each connection.
        text = f"{SERVER_KEY}{salt}{self.password}"
        return hashlib.md5(text.encode(), usedforsecurity=False).digest()
