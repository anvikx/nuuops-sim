"""How many laps a patrol command asks for."""

from enum import Enum


class PatrolMode(Enum):
    # NuuOps sends patrolOnce (ArclBridge.java:277). Plain patrol: ArclCommand.java:26.
    ONCE = "once"
    REPEATED = "repeated"
