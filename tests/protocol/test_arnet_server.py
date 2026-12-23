"""The ArNetworking server over real loopback sockets: login, catalog, one-shot and periodic."""

import asyncio

import pytest
from arcl_rig import ANY_FREE_PORT, LOOPBACK_HOST, FakeRangeDevicePort, run_scenario
from arnet_rig import (
    GET_LOC_STATE,
    LASER_1_CURRENT,
    PASSWORD,
    UPDATE_NUMBERS,
    USERNAME,
    make_handlers,
    started_arnet_server,
)

from nuuops_sim.protocol import (
    ArnetCredentials,
    ArnetLogin,
    ArnetLoginResult,
    ArnetPacketStream,
    ArnetPayloadReader,
    ArnetServer,
    arnet_commands,
)
from nuuops_sim.protocol.arnet_server import MAX_SESSION_COUNT

TICK_S = 0.1
SHORT_LOGIN_TIMEOUT_S = 0.05
# 3 points: u32 count, then 3 x (i32 x, i32 y).
LASER_1_PAYLOAD_HEX = "03000000ef030000d6ffffff060900002f030000a0ffffff30110000"
UNKNOWN_REQUEST = 9999


def test_introduction_gives_the_versions_the_port_and_a_new_salt_each_time() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            salts = []
            for _ in range(2):
                client = await rig.connect()
                reader = ArnetPayloadReader((await client.read()).payload)
                assert reader.text() == "alpha"
                assert reader.u16() == rig.server.bound_port
                reader.u32()
                reader.u32()
                salts.append(reader.text())
                assert reader.text() == "6MTX"
                await client.close()

            assert len(salts[0]) == 13
            assert salts[0] != salts[1]

    run_scenario(scenario)


def test_good_login_gets_connected_then_the_catalog() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            client = await rig.connect()

            catalog = await client.log_in()

            assert [packet.command for packet in catalog] == [129, 131, 133, 7]

    run_scenario(scenario)


@pytest.mark.parametrize(
    ("username", "password", "protocol_version", "reason"),
    [
        (USERNAME, "wrong", "6MTX", arnet_commands.REJECT_REASON_BAD_LOGIN),
        ("other", PASSWORD, "6MTX", arnet_commands.REJECT_REASON_BAD_LOGIN),
        (USERNAME, PASSWORD, "5MTX", arnet_commands.REJECT_REASON_WRONG_PROTOCOL),
    ],
)
def test_bad_login_is_rejected_with_its_reason_and_then_closed(
    username: str, password: str, protocol_version: str, reason: int
) -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            client = await rig.connect()
            await client.send_login(username, password, protocol_version)

            rejected = await client.read()

            assert rejected.command == arnet_commands.SERVER_REJECTED
            assert rejected.payload == bytes([reason])
            assert await client.is_closed_by_server()

    run_scenario(scenario)


def test_request_before_login_gets_no_reply_and_the_connection_is_closed() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            client = await rig.connect()
            await client.read()

            await client.send(LASER_1_CURRENT)

            assert await client.is_closed_by_server()

    run_scenario(scenario)


def test_client_that_does_not_log_in_is_dropped_after_the_time_limit() -> None:
    async def scenario() -> None:
        server = await asyncio.start_server(on_client, LOOPBACK_HOST, ANY_FREE_PORT)
        port = server.sockets[0].getsockname()[1]
        _, writer = await asyncio.open_connection(LOOPBACK_HOST, port)

        assert await login_result == ArnetLoginResult.TIMED_OUT

        writer.close()
        server.close()

    login_result: asyncio.Future[ArnetLoginResult]

    async def on_client(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        login = ArnetLogin(ArnetCredentials(USERNAME, PASSWORD), 7272, SHORT_LOGIN_TIMEOUT_S)
        login_result.set_result(await login.run(ArnetPacketStream(reader, writer)))
        writer.close()

    async def with_future() -> None:
        nonlocal login_result
        login_result = asyncio.get_running_loop().create_future()
        await scenario()

    run_scenario(with_future)


def test_one_shot_request_is_answered_at_once_on_the_same_number() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            client = await rig.connect_logged_in()

            await client.send(LASER_1_CURRENT)
            scan = await client.read()
            await client.send(GET_LOC_STATE)
            loc_state = await client.read()

            assert (scan.command, scan.payload.hex()) == (LASER_1_CURRENT, LASER_1_PAYLOAD_HEX)
            assert (loc_state.command, loc_state.payload.hex()) == (GET_LOC_STATE, "00f401")

    run_scenario(scenario)


def test_periodic_request_gets_one_reply_for_each_step() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            client = await rig.connect_logged_in()
            await client.request(LASER_1_CURRENT, 100)
            await rig.settle()

            for _ in range(3):
                rig.server.step(TICK_S)

            replies = [await client.read() for _ in range(3)]
            assert {(reply.command, reply.payload.hex()) for reply in replies} == {
                (LASER_1_CURRENT, LASER_1_PAYLOAD_HEX)
            }
            assert await client.is_silent()

    run_scenario(scenario)


def test_request_stop_ends_the_periodic_replies() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            client = await rig.connect_logged_in()
            await client.request(UPDATE_NUMBERS, 100)
            await rig.settle()
            rig.server.step(TICK_S)
            await client.read()

            await client.request_stop(UPDATE_NUMBERS)
            await rig.settle()
            rig.server.step(TICK_S)

            assert await client.is_silent()

    run_scenario(scenario)


def test_unknown_requests_get_no_reply_and_the_session_stays_open() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            client = await rig.connect_logged_in()

            await client.send(UNKNOWN_REQUEST)
            await client.request(UNKNOWN_REQUEST, 100)
            await rig.settle()
            rig.server.step(TICK_S)

            assert await client.is_silent()
            await client.send(GET_LOC_STATE)
            assert (await client.read()).command == GET_LOC_STATE

    run_scenario(scenario)


def test_frame_with_a_bad_checksum_closes_only_that_session() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            bad_client = await rig.connect_logged_in()
            good_client = await rig.connect_logged_in()

            bad_client.writer.write(bytes.fromhex("0f0c0800e7040000"))
            await bad_client.writer.drain()

            assert await bad_client.is_closed_by_server()
            await good_client.send(GET_LOC_STATE)
            assert (await good_client.read()).command == GET_LOC_STATE

    run_scenario(scenario)


def test_truncated_request_payload_closes_the_session() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            client = await rig.connect_logged_in()

            await client.send(arnet_commands.CLIENT_REQUEST, b"\xe7")

            assert await client.is_closed_by_server()

    run_scenario(scenario)


def test_each_session_has_its_own_subscriptions() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            subscriber = await rig.connect_logged_in()
            bystander = await rig.connect_logged_in()
            await subscriber.request(LASER_1_CURRENT, 100)
            await rig.settle()

            rig.server.step(TICK_S)

            assert (await subscriber.read()).command == LASER_1_CURRENT
            assert await bystander.is_silent()

    run_scenario(scenario)


def test_client_above_the_session_limit_is_closed_and_a_freed_place_is_reused() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            clients = [await rig.connect_logged_in() for _ in range(MAX_SESSION_COUNT)]

            extra_client = await rig.connect()
            assert await extra_client.is_closed_by_server()

            await clients[0].close()
            await rig.settle()
            late_client = await rig.connect()
            assert [packet.command for packet in await late_client.log_in()] == [129, 131, 133, 7]

    run_scenario(scenario)


def test_step_after_a_client_left_does_not_raise() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            client = await rig.connect_logged_in()
            await client.request(LASER_1_CURRENT, 100)
            await rig.settle()

            await client.close()
            await rig.settle()

            rig.server.step(TICK_S)

    run_scenario(scenario)


def test_stop_closes_open_sessions_and_can_be_called_twice() -> None:
    async def scenario() -> None:
        async with started_arnet_server() as rig:
            client = await rig.connect_logged_in()

            await rig.server.stop()
            await rig.server.stop()

            assert await client.is_closed_by_server()

    run_scenario(scenario)


def test_bound_port_before_start_is_an_error() -> None:
    server = ArnetServer(
        LOOPBACK_HOST,
        ANY_FREE_PORT,
        ArnetCredentials(USERNAME, PASSWORD),
        make_handlers(FakeRangeDevicePort()),
    )

    with pytest.raises(RuntimeError, match="not started"):
        _ = server.bound_port


def test_catalog_request_without_a_handler_fails_at_construction() -> None:
    handlers = make_handlers(FakeRangeDevicePort())[:-1]

    with pytest.raises(ValueError, match="one to one"):
        ArnetServer(LOOPBACK_HOST, ANY_FREE_PORT, ArnetCredentials(USERNAME, PASSWORD), handlers)
