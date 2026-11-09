import asyncio

import pytest

from nuuops_sim.runtime import FreeRunPacer, RealTimePacer
from nuuops_sim.runtime import real_time_pacer as rtp_module


class FakeWall:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


@pytest.fixture
def sleeps(monkeypatch):
    recorded = []

    async def fake_sleep(delay):
        recorded.append(delay)

    monkeypatch.setattr(rtp_module.asyncio, "sleep", fake_sleep)
    return recorded


def test_free_run_yields_to_other_tasks():
    async def scenario():
        seen = []

        async def other():
            seen.append("other")

        task = asyncio.create_task(other())
        await FreeRunPacer().wait_until(10**12)
        assert seen == ["other"]
        await task

    asyncio.run(scenario())


def test_real_time_first_call_anchors_without_waiting(sleeps):
    pacer = RealTimePacer(FakeWall())
    asyncio.run(pacer.wait_until(5_000_000))
    assert sleeps == [0]


def test_real_time_sleeps_until_wall_catches_virtual(sleeps):
    wall = FakeWall()
    pacer = RealTimePacer(wall)
    asyncio.run(pacer.wait_until(0))
    wall.now += 0.04
    asyncio.run(pacer.wait_until(100_000))
    assert sleeps == [0, pytest.approx(0.06)]


def test_real_time_behind_does_not_wait(sleeps):
    wall = FakeWall()
    pacer = RealTimePacer(wall)
    asyncio.run(pacer.wait_until(0))
    wall.now += 1.0
    asyncio.run(pacer.wait_until(100_000))
    assert sleeps == [0, 0.0]


def _runs_other_task_before_return(pacer, virtual_now_us):
    """True when a task created just before the call runs before wait_until returns."""

    async def scenario():
        seen = []

        async def other():
            seen.append("other")

        task = asyncio.create_task(other())
        await pacer.wait_until(virtual_now_us)
        has_run = seen == ["other"]
        await task
        return has_run

    return asyncio.run(scenario())


def test_real_time_behind_still_lets_the_server_run():
    # A tick slower than its period (seen in Docker on arm64) must not starve the ARCL server
    # task: with no yield, the accept never ran and clients got no password prompt.
    wall = FakeWall()
    pacer = RealTimePacer(wall)
    asyncio.run(pacer.wait_until(0))
    wall.now += 1.0

    assert _runs_other_task_before_return(pacer, 100_000)


def test_real_time_first_call_lets_the_server_run():
    assert _runs_other_task_before_return(RealTimePacer(FakeWall()), 0)
