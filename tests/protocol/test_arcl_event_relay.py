import logging

import pytest
from arcl_rig import run_scenario, started_server

from nuuops_sim.event.going_to import GoingTo
from nuuops_sim.protocol import ArclEventRelay, ArclLineFormatter


def test_relay_broadcasts_formatted_event_to_every_logged_in_client() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            first = await rig.connect_logged_in()
            second = await rig.connect_logged_in()
            waiting = await rig.connect()
            await waiting.read_line()
            relay = ArclEventRelay(rig.server, ArclLineFormatter())

            relay.on_navigation_event(GoingTo(stamp_us=0, goal_name="Stage"))
            rig.server.flush(0)

            assert await first.read_line() == "Going to Stage"
            assert await second.read_line() == "Going to Stage"
            assert await waiting.is_silent()

    run_scenario(scenario)


def test_relay_logs_each_event_without_a_client(caplog: pytest.LogCaptureFixture) -> None:
    caplog.set_level(logging.INFO, logger="nuuops_sim.protocol.arcl_event_relay")

    async def scenario() -> None:
        async with started_server() as rig:
            relay = ArclEventRelay(rig.server, ArclLineFormatter())
            relay.on_navigation_event(GoingTo(stamp_us=0, goal_name="Stage"))

    run_scenario(scenario)

    assert caplog.record_tuples == [
        ("nuuops_sim.protocol.arcl_event_relay", logging.INFO, "robot: Going to Stage")
    ]
