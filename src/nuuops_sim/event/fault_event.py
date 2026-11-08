from collections.abc import Mapping
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class FaultEvent:
    """A scenario fault was applied."""

    stamp_us: int
    fault_type: str
    detail: Mapping[str, object]
