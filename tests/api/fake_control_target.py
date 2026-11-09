from nuuops_sim.api import LogPage, RunStatus
from nuuops_sim.config import FaultBody


class FakeControlTarget:
    def __init__(self) -> None:
        self.is_paused = False
        self.calls: list[str] = []
        self.faults: list[FaultBody] = []
        self.log_requests: list[tuple[int, int]] = []
        self.failure: Exception | None = None

    def status(self) -> RunStatus:
        if self.failure is not None:
            raise self.failure
        return RunStatus("demo", "free_run", self.is_paused, 7, 700_000, ())

    def pause(self) -> None:
        self.calls.append("pause")
        self.is_paused = True

    def resume(self) -> None:
        self.calls.append("resume")
        self.is_paused = False

    def step_once(self) -> None:
        self.calls.append("step")

    def stop(self) -> None:
        self.calls.append("stop")

    def queue_fault(self, body: FaultBody) -> None:
        self.faults.append(body)

    def read_log(self, after_line: int, max_records: int) -> LogPage:
        self.log_requests.append((after_line, max_records))
        return LogPage(({"type": "tick"},), after_line + 1)
