from collections.abc import Mapping
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class LogPage:
    """Records after a line number. next_after_line is the value for the following request."""

    records: tuple[Mapping[str, object], ...]
    next_after_line: int
