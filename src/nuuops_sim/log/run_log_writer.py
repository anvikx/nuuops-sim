import json
from collections.abc import Mapping
from pathlib import Path
from types import TracebackType
from typing import Self, TextIO

HEADER_TYPE = "header"


class RunLogWriter:
    """Streams JSON lines to disk, one flush per record, no history in memory."""

    def __init__(self, path: Path) -> None:
        self._path = path
        self._file: TextIO | None = None
        self._is_closed = False

    @property
    def path(self) -> Path:
        return self._path

    def open(self, header: Mapping[str, object]) -> None:
        if self._file is not None or self._is_closed:
            msg = "run log already opened"
            raise RuntimeError(msg)
        # Held open for the whole run; close() releases it.
        self._file = self._path.open("w", encoding="utf-8")
        self._write_record({"type": HEADER_TYPE, **header})

    def write(self, record_type: str, stamp_us: int, payload: Mapping[str, object]) -> None:
        self._write_record({"type": record_type, "stamp_us": stamp_us, "payload": payload})

    def close(self) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None
        self._is_closed = True

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        self.close()

    def _write_record(self, record: Mapping[str, object]) -> None:
        if self._file is None:
            msg = "run log is not open (never opened or already closed)"
            raise RuntimeError(msg)
        self._file.write(json.dumps(record, separators=(",", ":")) + "\n")
        self._file.flush()
