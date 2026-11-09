import json
from collections.abc import Mapping
from dataclasses import dataclass, field
from http import HTTPStatus


@dataclass(frozen=True, slots=True)
class HttpResponse:
    status: int
    body: Mapping[str, object]
    extra_headers: Mapping[str, str] = field(default_factory=dict)

    def to_bytes(self) -> bytes:
        payload = json.dumps(self.body, separators=(",", ":")).encode()
        lines = [
            f"HTTP/1.1 {self.status} {HTTPStatus(self.status).phrase}",
            "Content-Type: application/json",
            f"Content-Length: {len(payload)}",
            "Connection: close",
            *(f"{name}: {value}" for name, value in self.extra_headers.items()),
            "",
            "",
        ]
        return "\r\n".join(lines).encode() + payload
