from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class TaskFailed:
    """A doTask task gave up: blocked too long, or refused at the start."""

    stamp_us: int
    task_label: str
    reason: str
