from arcl_rig import run_scenario, started_server

from nuuops_sim.protocol import ArclSessionEnd

ONE_SECOND_US = 1_000_000


def test_flush_sends_only_due_lines_in_order() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            client = await rig.connect_logged_in()
            rig.server.send_to("arcl-1", "first")
            rig.server.delay_output(delay_ms=500, duration_s=1.0)
            rig.server.send_to("arcl-1", "held")
            rig.server.flush(0)
            assert await client.read_line() == "first"
            assert await client.is_silent()

            rig.server.flush(500_000)
            assert await client.read_line() == "held"

    run_scenario(scenario)


def test_nothing_is_written_before_flush() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            client = await rig.connect_logged_in()
            rig.server.send_to("arcl-1", "queued")
            assert await client.is_silent()
            assert rig.listener.sent == []

    run_scenario(scenario)


def test_listener_sees_exactly_the_written_lines_with_flush_stamp() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            client = await rig.connect_logged_in()
            rig.server.send_to("arcl-1", "one")
            rig.server.send_to("arcl-1", "two")
            rig.server.flush(300_000)
            assert await client.read_lines(2) == ["one", "two"]
            assert rig.listener.sent == [
                (300_000, "arcl-1", "one"),
                (300_000, "arcl-1", "two"),
            ]

    run_scenario(scenario)


def test_listener_does_not_see_dropped_lines_or_lines_of_departed_sessions() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            leaver = await rig.connect_logged_in()
            stayer = await rig.connect_logged_in()
            leaver.writer.close()
            await rig.ends.get()
            rig.server.drop_next_lines(1)
            rig.server.send_to("arcl-2", "dropped")
            rig.server.send_to("arcl-1", "to leaver")
            rig.server.send_to("arcl-2", "kept")
            rig.server.flush(0)
            assert await stayer.read_line() == "kept"
            assert rig.listener.lines() == ["kept"]

    run_scenario(scenario)


def test_delay_output_delays_lines_by_virtual_time_only() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            client = await rig.connect_logged_in()
            rig.server.flush(0)
            rig.server.delay_output(delay_ms=2000, duration_s=1.0)
            rig.server.send_to("arcl-1", "slow")
            rig.server.flush(ONE_SECOND_US)
            assert await client.is_silent()

            rig.server.flush(2 * ONE_SECOND_US)
            assert await client.read_line() == "slow"
            assert rig.listener.sent == [(2 * ONE_SECOND_US, "arcl-1", "slow")]

    run_scenario(scenario)


def test_drop_next_lines_loses_lines_on_the_wire() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            client = await rig.connect_logged_in()
            rig.server.drop_next_lines(2)
            for text in ("a", "b", "c"):
                rig.server.send_to("arcl-1", text)
            rig.server.flush(0)
            assert await client.read_line() == "c"
            assert await client.is_silent()

    run_scenario(scenario)


def test_reorder_next_lines_reverses_them_on_the_wire() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            client = await rig.connect_logged_in()
            rig.server.reorder_next_lines(3)
            for text in ("Stopping", "Stopped", "after"):
                rig.server.send_to("arcl-1", text)
            rig.server.flush(0)
            assert await client.read_lines(3) == ["after", "Stopped", "Stopping"]

    run_scenario(scenario)


def test_drop_connection_ends_every_session_and_clients_can_log_in_again() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            first = await rig.connect_logged_in()
            second = await rig.connect_logged_in()
            rig.server.drop_connection()
            await first.wait_for_close()
            await second.wait_for_close()
            ends = {await rig.ends.get(), await rig.ends.get()}
            assert ends == {
                ("arcl-1", ArclSessionEnd.CONNECTION_DROPPED),
                ("arcl-2", ArclSessionEnd.CONNECTION_DROPPED),
            }

            reconnected = await rig.connect_logged_in()
            rig.server.send_to("arcl-3", "welcome back")
            rig.server.flush(0)
            assert await reconnected.read_line() == "welcome back"

    run_scenario(scenario)
