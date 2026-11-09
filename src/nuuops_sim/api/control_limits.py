from dataclasses import dataclass

DEFAULT_MAX_LINE_BYTES = 4096
DEFAULT_MAX_HEADER_COUNT = 50
DEFAULT_MAX_BODY_BYTES = 16384
DEFAULT_READ_TIMEOUT_S = 5.0
DEFAULT_MAX_CONNECTIONS = 8


@dataclass(frozen=True, slots=True)
class ControlLimits:
    """Bounds on one client. The API has no auth, so nothing a client sends may grow memory
    or hold a connection without a limit.
    """

    max_line_bytes: int = DEFAULT_MAX_LINE_BYTES
    max_header_count: int = DEFAULT_MAX_HEADER_COUNT
    max_body_bytes: int = DEFAULT_MAX_BODY_BYTES
    read_timeout_s: float = DEFAULT_READ_TIMEOUT_S
    max_connections: int = DEFAULT_MAX_CONNECTIONS
