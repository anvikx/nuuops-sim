from dataclasses import dataclass

from nuuops_sim.event.interruptible_activity import InterruptibleActivity


@dataclass(frozen=True, slots=True)
class Interrupted:
    """A new command cut off the running activity."""

    stamp_us: int
    interrupted_activity: InterruptibleActivity
