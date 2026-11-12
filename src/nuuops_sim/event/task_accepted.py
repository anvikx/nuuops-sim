from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class TaskAccepted:
    """The robot took a doTask command. It sends this before it starts."""

    stamp_us: int
    task_label: str
