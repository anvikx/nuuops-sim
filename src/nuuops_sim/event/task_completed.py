from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class TaskCompleted:
    """A doTask task reached its distance or heading."""

    stamp_us: int
    task_label: str
