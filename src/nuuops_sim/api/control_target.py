from typing import Protocol

from nuuops_sim.api.log_page import LogPage
from nuuops_sim.api.run_status import RunStatus
from nuuops_sim.config import FaultBody


class ControlTarget(Protocol):
    """What the HTTP API needs from the running sim. The api layer is below app, so app
    implements this and the api never imports it.
    """

    def status(self) -> RunStatus: ...

    def pause(self) -> None: ...

    def resume(self) -> None: ...

    def step_once(self) -> None:
        """Run one tick. Only valid while paused."""

    def stop(self) -> None: ...

    def queue_fault(self, body: FaultBody) -> None:
        """Apply the fault at the start of the next tick, not now."""

    def read_log(self, after_line: int, max_records: int) -> LogPage: ...
