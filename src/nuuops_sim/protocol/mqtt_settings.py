from dataclasses import dataclass, field
from pathlib import Path
from urllib.parse import urlsplit

MQTTS_SCHEME = "mqtts"
DEFAULT_MQTTS_PORT = 8883
DEFAULT_CLIENT_ID = "nuuops-sim"


@dataclass(frozen=True, slots=True)
class MqttSettings:
    """Where and as whom the sim publishes. TLS only: NuuOps dials ssl:// and the robot broker
    has no plain listener.
    """

    host: str
    port: int
    username: str
    # repr=False: logged or printed settings must never show the password.
    password: str = field(repr=False)
    ca_file: Path
    client_id: str = DEFAULT_CLIENT_ID

    def broker_address(self) -> str:
        """host:port for logs. Never holds the login."""
        return f"{self.host}:{self.port}"

    @classmethod
    def from_url(cls, url: str, username: str, password: str, ca_file: Path) -> "MqttSettings":
        """Parses mqtts://host[:port]. Credentials in the URL are refused: ps shows the URL."""
        # The errors never echo the URL: a mistyped one can still hold a login.
        parts = urlsplit(url)
        if parts.username is not None or parts.password is not None:
            msg = "MQTT URL must not hold credentials, set them in the environment"
            raise ValueError(msg)
        if parts.scheme != MQTTS_SCHEME:
            msg = f"MQTT URL must start with {MQTTS_SCHEME}://, got {parts.scheme}://"
            raise ValueError(msg)
        if not parts.hostname or parts.path not in {"", "/"}:
            msg = f"MQTT URL must be {MQTTS_SCHEME}://host[:port]"
            raise ValueError(msg)
        return cls(
            host=parts.hostname,
            port=parts.port or DEFAULT_MQTTS_PORT,
            username=username,
            password=password,
            ca_file=ca_file,
        )
