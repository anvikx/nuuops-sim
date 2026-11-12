"""doTask with an unknown task or a bad argument. The robot answers it with two lines."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class TaskErrorCommand:
    command_text: str
    reason: str
