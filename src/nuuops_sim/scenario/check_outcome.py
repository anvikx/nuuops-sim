from dataclasses import dataclass


@dataclass(frozen=True)
class CheckOutcome:
    check_name: str
    is_passed: bool
    reason: str
    decided_at_us: int
