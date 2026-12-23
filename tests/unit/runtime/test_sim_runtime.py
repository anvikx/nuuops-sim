import asyncio
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from nuuops_sim.log.run_log_writer import RunLogWriter
from nuuops_sim.model import Pose
from nuuops_sim.port import PersonMoveInput
from nuuops_sim.protocol import StopCommand
from nuuops_sim.runtime import (
    CommandInbox,
    Pacer,
    ScenarioHooks,
    SimClock,
    SimRuntime,
    TickParticipants,
)
from nuuops_sim.scenario.scenario_runner import ScenarioRunner

STOP = StopCommand("stop")


class RecordingPacer(Pacer):
    def __init__(self, calls: MagicMock) -> None:
        self._calls = calls

    async def wait_until(self, virtual_now_us: int) -> None:
        self._calls.pacer.wait_until(virtual_now_us)
        await asyncio.sleep(0)


class Rig:
    """Every collaborator is a mock child of one parent, so call order is one list."""

    def __init__(
        self,
        tmp_path: Path,
        finish_after_ticks: int | None = None,
        person_move_input: PersonMoveInput | None = None,
    ) -> None:
        self.calls = MagicMock()
        self.inbox = CommandInbox()
        self.clock = SimClock()
        self.finish_after_ticks = finish_after_ticks
        names = (
            "executor",
            "manual_driver",
            "frame_drawer",
            "obstacles",
            "navigation",
            "body",
            "engine",
            "sensors",
            "server",
        )
        self.mocks = {name: MagicMock() for name in names}
        for name, mock in self.mocks.items():
            self.calls.attach_mock(mock, name)
        self.mocks["engine"].true_pose.return_value = Pose(1.0, 2.0, 3.0)
        self.mocks["obstacles"].obstacle_poses.return_value = ()
        self.battery = MagicMock()
        self.calls.attach_mock(self.battery, "battery")
        self.scenario = MagicMock()
        self.calls.attach_mock(self.scenario, "scenario")
        self.scenario.is_finished.side_effect = self._is_finished
        self.log = RunLogWriter(tmp_path / "run.jsonl")
        self.log.open({})
        parts = TickParticipants(
            inbox=self.inbox,
            after_sensors=(self.battery,),
            person_move_input=person_move_input,
            **self.mocks,
        )
        self.runtime = SimRuntime(
            self.clock, RecordingPacer(self.calls), parts, self.scenario, self.log
        )

    def _is_finished(self, _now_us: int) -> bool:
        return (
            self.finish_after_ticks is not None
            and self.clock.tick_count() >= self.finish_after_ticks
        )

    def names(self) -> list[str]:
        return [call[0] for call in self.calls.mock_calls if not call[0].startswith("scenario.is_")]


def test_one_tick_runs_steps_in_fixed_order(tmp_path: Path):
    rig = Rig(tmp_path)
    rig.inbox.submit("arcl-1", STOP)
    rig.runtime.pause()
    rig.runtime.step_once()
    assert rig.names() == [
        "sensors.prime",
        "scenario.apply_due_faults",
        "executor.execute",
        # After the commands, so a goto in this tick takes control from held keys.
        "manual_driver.step",
        "obstacles.step",
        "obstacles.obstacle_poses",
        "engine.set_obstacle_poses",
        "navigation.step",
        "body.step",
        "engine.step",
        "sensors.step",
        "battery.step",
        "navigation.post_step",
        "server.flush",
        "engine.true_pose",
        "scenario.evaluate_checks",
    ]


def test_window_draws_every_second_tick_after_the_replies(tmp_path: Path):
    # A draw blocks the event loop. The replies of the tick go out first, and a draw on every
    # tick made the tick longer than its 100 ms period.
    rig = Rig(tmp_path)
    rig.runtime.pause()
    for _ in range(4):
        rig.runtime.step_once()

    names = rig.names()
    assert names.count("frame_drawer.draw_frame") == 2
    assert names[-1] == "frame_drawer.draw_frame"
    assert names[-2] == "scenario.evaluate_checks"


def test_tick_passes_time_and_session(tmp_path: Path):
    rig = Rig(tmp_path)
    rig.inbox.submit("arcl-7", STOP)
    rig.runtime.pause()
    rig.runtime.step_once()
    rig.mocks["executor"].execute.assert_called_once_with("arcl-7", STOP)
    rig.mocks["sensors"].step.assert_called_once_with(0.1, 100_000)
    rig.mocks["server"].flush.assert_called_once_with(100_000)
    rig.mocks["engine"].step.assert_called_once_with(0.1)


def test_command_from_tick_n_runs_in_tick_n_plus_1(tmp_path: Path):
    rig = Rig(tmp_path, finish_after_ticks=2)
    rig.mocks["navigation"].step.side_effect = lambda _dt_s: (
        rig.inbox.submit("arcl-1", STOP) if rig.clock.tick_count() == 1 else None
    )
    asyncio.run(rig.runtime.run())
    names = rig.names()
    executed_at = names.index("executor.execute")
    second_tick_start = [i for i, n in enumerate(names) if n == "scenario.apply_due_faults"][1]
    assert executed_at == second_tick_start + 1
    assert names.count("executor.execute") == 1


def test_prime_runs_once_before_first_tick(tmp_path: Path):
    rig = Rig(tmp_path, finish_after_ticks=3)
    asyncio.run(rig.runtime.run())
    names = rig.names()
    assert names[0] == "sensors.prime"
    assert names.count("sensors.prime") == 1
    rig.mocks["sensors"].prime.assert_called_once_with(0)


def test_finished_scenario_ends_run(tmp_path: Path):
    rig = Rig(tmp_path, finish_after_ticks=3)
    asyncio.run(rig.runtime.run())
    assert rig.clock.tick_count() == 3


def test_stop_ends_run(tmp_path: Path):
    rig = Rig(tmp_path)

    def stop_at_tick_two(_now_us: int) -> None:
        if rig.clock.tick_count() == 2:
            rig.runtime.stop()

    rig.scenario.evaluate_checks.side_effect = stop_at_tick_two
    asyncio.run(rig.runtime.run())
    assert rig.clock.tick_count() == 2


def test_stop_wakes_a_paused_run(tmp_path: Path):
    rig = Rig(tmp_path)

    async def scenario() -> None:
        rig.runtime.pause()
        task = asyncio.create_task(rig.runtime.run())
        await asyncio.sleep(0.01)
        rig.runtime.stop()
        await asyncio.wait_for(task, 1.0)

    asyncio.run(scenario())
    assert rig.clock.tick_count() == 0


def test_paused_run_ticks_only_on_step_once(tmp_path: Path):
    rig = Rig(tmp_path)

    async def scenario() -> None:
        rig.runtime.pause()
        task = asyncio.create_task(rig.runtime.run())
        await asyncio.sleep(0.01)
        assert rig.clock.tick_count() == 0
        rig.runtime.step_once()
        await asyncio.sleep(0.01)
        assert rig.clock.tick_count() == 1
        rig.runtime.stop()
        await asyncio.wait_for(task, 1.0)

    asyncio.run(scenario())


def test_pause_releases_the_person_keys(tmp_path: Path):
    # A key release that comes while the run stands still can be lost. The person must
    # not walk on at resume from a key that was held at the pause.
    person_move_input = MagicMock(spec=PersonMoveInput)
    rig = Rig(tmp_path, person_move_input=person_move_input)

    rig.runtime.pause()

    person_move_input.release.assert_called_once_with()


def test_resume_continues_ticks(tmp_path: Path):
    rig = Rig(tmp_path, finish_after_ticks=2)

    async def scenario() -> None:
        rig.runtime.pause()
        task = asyncio.create_task(rig.runtime.run())
        await asyncio.sleep(0.01)
        rig.runtime.resume()
        await asyncio.wait_for(task, 1.0)

    asyncio.run(scenario())
    assert rig.clock.tick_count() == 2


def test_step_once_needs_pause(tmp_path: Path):
    rig = Rig(tmp_path)
    with pytest.raises(RuntimeError):
        rig.runtime.step_once()
    assert rig.clock.tick_count() == 0


def test_tick_exception_propagates(tmp_path: Path):
    rig = Rig(tmp_path)
    rig.mocks["body"].step.side_effect = ValueError("boom")
    with pytest.raises(ValueError, match="boom"):
        asyncio.run(rig.runtime.run())


def test_tick_record_is_logged(tmp_path: Path):
    rig = Rig(tmp_path, finish_after_ticks=1)
    asyncio.run(rig.runtime.run())
    rig.log.close()
    last = (tmp_path / "run.jsonl").read_text().splitlines()[-1]
    assert last == (
        '{"type":"tick","stamp_us":100000,"payload":'
        '{"tick_count":1,"x_mm":1.0,"y_mm":2.0,"heading_deg":3.0}}'
    )


def test_pacer_waits_with_virtual_time(tmp_path: Path):
    rig = Rig(tmp_path, finish_after_ticks=2)
    asyncio.run(rig.runtime.run())
    waits = [c.args[0] for c in rig.calls.mock_calls if c[0] == "pacer.wait_until"]
    assert waits == [100_000]


def test_scenario_runner_fits_hooks():
    def as_hooks(runner: ScenarioRunner) -> ScenarioHooks:
        return runner

    runner = MagicMock(spec=ScenarioRunner)
    assert as_hooks(runner) is runner
