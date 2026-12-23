from dataclasses import dataclass

from nuuops_sim.protocol.arnet_credentials import ArnetCredentials

MAX_TCP_PORT = 65535


@dataclass(frozen=True, slots=True)
class ArnetSettings:
    """Where the ArNetworking server listens and the one login it accepts."""

    host: str
    # 0 asks the OS for a free port.
    port: int
    credentials: ArnetCredentials

    def __post_init__(self) -> None:
        if not 0 <= self.port <= MAX_TCP_PORT:
            msg = f"ArNetworking port must be in [0, {MAX_TCP_PORT}], got {self.port}"
            raise ValueError(msg)
