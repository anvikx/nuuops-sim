from typing import Protocol


class ScenarioHooks(Protocol):
    """What the tick loop needs from a scenario. runtime cannot import scenario (sibling layer)."""

    def apply_due_faults(self, now_us: int) -> None: ...

    def evaluate_checks(self, now_us: int) -> None: ...

    def is_finished(self, now_us: int) -> bool: ...
