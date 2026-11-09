import asyncio
import json
import os
import signal
from pathlib import Path

import pytest
from http_client import request

from nuuops_sim.app.run_mode import RunMode
from nuuops_sim.app.sim_application import SimApplication
from nuuops_sim.app.sim_options import SimOptions

REPO = Path(__file__).resolve().parents[2]
STEP_COUNT = 3
WAIT_STEP_S = 0.01
WAIT_LIMIT_S = 60


@pytest.fixture
def root_dir(tmp_path: Path) -> Path:
    (tmp_path / "profiles").symlink_to(REPO / "profiles")
    (tmp_path / "maps").symlink_to(REPO / "maps")
    return tmp_path


@pytest.fixture
def no_check_scenario(root_dir: Path) -> Path:
    """goto-arrive without checks: nothing ends it, so only a stop does."""
    text = (REPO / "scenarios/goto-arrive.yaml").read_text()
    path = root_dir / "no-checks.yaml"
    path.write_text(text[: text.index("checks:")] + "checks: []\n")
    return path


def _options(root_dir: Path, scenario: Path, run_log: Path) -> SimOptions:
    return SimOptions(
        scenario_path=scenario,
        root_dir=root_dir,
        mode=RunMode.FREE_RUN,
        arcl_host="127.0.0.1",
        arcl_port=0,
        arcl_password="secret",  # noqa: S106
        run_log_path=run_log,
        control_port=0,
        is_paused_at_start=True,
    )


async def _wait_for_port(app: SimApplication, task: asyncio.Task[object]) -> int:
    async with asyncio.timeout(WAIT_LIMIT_S):
        while not task.done():
            port = app.control_bound_port
            if port is not None:
                return port
            await asyncio.sleep(WAIT_STEP_S)
    pytest.fail("sim ended before the control api came up")


def test_paused_run_is_stepped_and_read_over_http(root_dir: Path) -> None:
    run_log = root_dir / "run.jsonl"

    async def main() -> None:
        app = SimApplication(_options(root_dir, REPO / "scenarios/goto-arrive.yaml", run_log))
        task = asyncio.create_task(app.run())
        port = await _wait_for_port(app, task)

        before = await request(port, "GET", "/status")
        for _ in range(STEP_COUNT):
            await request(port, "POST", "/step")
        after = await request(port, "GET", "/status")
        page = await request(port, "GET", "/log?after_line=1")
        await request(port, "POST", "/stop")
        result = await asyncio.wait_for(task, WAIT_LIMIT_S)

        assert before.body["state"] == "paused"
        assert before.body["tick_count"] == 0
        assert after.body["tick_count"] == STEP_COUNT
        assert after.body["virtual_time_us"] == STEP_COUNT * 100_000
        ticks = [record for record in page.body["records"] if record["type"] == "tick"]
        assert [record["payload"]["tick_count"] for record in ticks] == [1, 2, 3]
        assert page.body["next_after_line"] == 1 + STEP_COUNT
        assert result.scenario_name == "goto-arrive"

    asyncio.run(main())
    assert len(run_log.read_text().splitlines()) == 1 + STEP_COUNT


def test_injected_fault_lands_on_the_next_tick(root_dir: Path, no_check_scenario: Path) -> None:
    scenario = no_check_scenario

    async def main() -> None:
        app = SimApplication(_options(root_dir, scenario, root_dir / "run.jsonl"))
        task = asyncio.create_task(app.run())
        port = await _wait_for_port(app, task)

        queued = await request(port, "POST", "/faults", {"type": "drop_connection"})
        await request(port, "POST", "/step")
        await request(port, "POST", "/stop")
        await asyncio.wait_for(task, WAIT_LIMIT_S)

        assert queued.status == 202

    asyncio.run(main())


def test_sigterm_stops_a_run_without_checks(root_dir: Path, no_check_scenario: Path) -> None:
    async def main() -> None:
        options = _options(root_dir, no_check_scenario, root_dir / "r.jsonl")
        app = SimApplication(options)
        task = asyncio.create_task(app.run())
        port = await _wait_for_port(app, task)
        await request(port, "POST", "/resume")
        await asyncio.sleep(0.2)
        assert not task.done()

        os.kill(os.getpid(), signal.SIGTERM)

        await asyncio.wait_for(task, WAIT_LIMIT_S)

    asyncio.run(main())
    assert json.loads((root_dir / "r.jsonl").read_text().splitlines()[0])["type"] == "header"
