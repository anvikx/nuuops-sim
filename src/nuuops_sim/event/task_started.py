from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class TaskStarted:
    """A doTask task started."""

    stamp_us: int
    task_label: str
