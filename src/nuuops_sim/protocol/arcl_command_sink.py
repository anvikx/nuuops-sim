"""Where a session hands parsed commands. Runtime implements it with the command inbox."""

from abc import ABC, abstractmethod

from nuuops_sim.protocol.arcl_command import ArclCommand


class ArclCommandSink(ABC):
    @abstractmethod
    def submit(self, session_id: str, command: ArclCommand) -> None:
        """Queue a command for the next tick. Must not block."""
