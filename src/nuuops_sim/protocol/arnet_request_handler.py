from typing import Protocol


class ArnetRequestHandler(Protocol):
    """Builds the reply payload of one catalog request from the robot state of this tick."""

    @property
    def name(self) -> str:
        """The catalog name of the request this handler answers."""
        ...

    def reply_payload(self) -> bytes: ...
