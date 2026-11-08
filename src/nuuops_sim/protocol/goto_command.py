"""goto <goal name>. NuuOps sends the goal name unquoted (ArclCommand.java:110-112)."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class GotoCommand:
    command_text: str
    goal_name: str
