import logging

import pytest
from arcl_rig import PASSWORD, QueueSink, run_scenario, started_server

from nuuops_sim.protocol import ArclSessionEnd, StopCommand


def test_two_clients_both_receive_broadcast() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            first = await rig.connect_logged_in()
            second = await rig.connect_logged_in()
            rig.server.broadcast("Arrived at Stage")
            rig.server.flush(0)
            assert await first.read_line() == "Arrived at Stage"
            assert await second.read_line() == "Arrived at Stage"

    run_scenario(scenario)


def test_send_to_reaches_only_its_session() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            first = await rig.connect_logged_in()
            second = await rig.connect_logged_in()
            rig.server.send_to("arcl-2", "reply")
            rig.server.broadcast("marker")
            rig.server.flush(0)
            assert await second.read_line() == "reply"
            assert await first.read_line() == "marker"

    run_scenario(scenario)


def test_send_to_unknown_session_is_dropped() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            rig.server.send_to("arcl-99", "reply")
            rig.server.flush(0)

    run_scenario(scenario)


def test_client_at_password_prompt_gets_no_broadcast() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            waiting = await rig.connect()
            assert await waiting.read_line() == "Enter password:"
            member = await rig.connect_logged_in()
            rig.server.broadcast("Arrived at Stage")
            rig.server.flush(0)
            assert await member.read_line() == "Arrived at Stage"
            await waiting.send(PASSWORD)
            assert (await waiting.read_line()).startswith("Welcome")

    run_scenario(scenario)


def test_only_a_logged_in_client_counts_as_logged_in() -> None:
    # The scripted wire tap uses this to show pushes to the checks only when no client gets them.
    async def scenario() -> None:
        async with started_server() as rig:
            waiting = await rig.connect()
            assert await waiting.read_line() == "Enter password:"
            assert not rig.server.has_logged_in_session()

            await rig.connect_logged_in()
            assert rig.server.has_logged_in_session()

    run_scenario(scenario)


def test_disconnected_client_is_removed_and_others_still_get_pushes() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            leaver = await rig.connect_logged_in()
            stayer = await rig.connect_logged_in()
            leaver.writer.close()
            assert await rig.ends.get() == ("arcl-1", ArclSessionEnd.CLIENT_DISCONNECTED)
            rig.server.send_to("arcl-1", "late reply")
            rig.server.broadcast("Arrived at Stage")
            rig.server.flush(0)
            assert await stayer.read_line() == "Arrived at Stage"

    run_scenario(scenario)


def test_stop_closes_clients_and_is_idempotent() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            client = await rig.connect_logged_in()
            await rig.server.stop()
            assert await client.reader.read() == b""
            await rig.server.stop()

    run_scenario(scenario)


def test_commands_from_two_clients_carry_distinct_session_ids() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            first = await rig.connect_logged_in()
            second = await rig.connect_logged_in()
            await first.send("stop")
            await second.send("stop")
            assert isinstance(rig.sink, QueueSink)
            received = [await rig.sink.received.get(), await rig.sink.received.get()]
            assert {session_id for session_id, _ in received} == {"arcl-1", "arcl-2"}
            assert all(isinstance(command, StopCommand) for _, command in received)

    run_scenario(scenario)


SERVER_LOGGER = "nuuops_sim.protocol.arcl_server"


def test_client_connect_and_end_are_logged(caplog: pytest.LogCaptureFixture) -> None:
    caplog.set_level(logging.INFO, logger=SERVER_LOGGER)

    async def scenario() -> None:
        async with started_server() as rig:
            client = await rig.connect_logged_in()
            client.writer.close()
            await rig.ends.get()

    run_scenario(scenario)

    assert (SERVER_LOGGER, logging.INFO, "ARCL arcl-1 connected") in caplog.record_tuples
    assert (
        SERVER_LOGGER,
        logging.INFO,
        "ARCL arcl-1 ended: client_disconnected",
    ) in caplog.record_tuples


def test_error_reply_is_a_warning_and_other_replies_are_debug(
    caplog: pytest.LogCaptureFixture,
) -> None:
    caplog.set_level(logging.DEBUG, logger=SERVER_LOGGER)

    async def scenario() -> None:
        async with started_server() as rig:
            client = await rig.connect_logged_in()
            rig.server.send_to("arcl-1", "Unknown command bogus")
            rig.server.send_to("arcl-1", "Status: Stopped")
            rig.server.flush(0)
            await client.read_lines(2)

    run_scenario(scenario)

    assert (
        SERVER_LOGGER,
        logging.WARNING,
        "ARCL arcl-1 > Unknown command bogus",
    ) in caplog.record_tuples
    assert (SERVER_LOGGER, logging.DEBUG, "ARCL arcl-1 > Status: Stopped") in caplog.record_tuples
