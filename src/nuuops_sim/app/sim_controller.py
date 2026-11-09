from nuuops_sim.api import LogPage, RunStatus
from nuuops_sim.app.run_mode import RunMode
from nuuops_sim.config import FaultBody
from nuuops_sim.log import RunLogReader, RunLogWriter
from nuuops_sim.runtime import SimClock, SimRuntime
from nuuops_sim.scenario.scenario_runner import ScenarioRunner


class SimController:
    """Gives the HTTP API (api.ControlTarget) its view of the running sim."""

    def __init__(
        self,
        scenario_name: str,
        run_mode: RunMode,
        runtime: SimRuntime,
        clock: SimClock,
        runner: ScenarioRunner,
        run_log: RunLogWriter,
    ) -> None:
        self._scenario_name = scenario_name
        self._run_mode = run_mode
        self._runtime = runtime
        self._clock = clock
        self._runner = runner
        self._log_reader = RunLogReader(run_log.path)

    def status(self) -> RunStatus:
        return RunStatus(
            self._scenario_name,
            self._run_mode.value,
            self._runtime.is_paused(),
            self._clock.tick_count(),
            self._clock.now_us(),
            self._runner.result().outcomes,
        )

    def pause(self) -> None:
        self._runtime.pause()

    def resume(self) -> None:
        self._runtime.resume()

    def step_once(self) -> None:
        self._runtime.step_once()

    def stop(self) -> None:
        self._runtime.stop()

    def queue_fault(self, body: FaultBody) -> None:
        self._runner.inject_fault(body)

    def read_log(self, after_line: int, max_records: int) -> LogPage:
        records, next_after_line = self._log_reader.read_after(after_line, max_records)
        return LogPage(tuple(records), next_after_line)
