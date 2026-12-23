"""The scan faults of the ArNetworking server over real loopback sockets."""

from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from dataclasses import dataclass

import pytest
from arcl_rig import ANY_FREE_PORT, LOOPBACK_HOST, FakeRangeDevicePort, run_scenario
from arnet_rig import (
    LASER_1_CURRENT,
    PASSWORD,
    UPDATE_NUMBERS,
    USERNAME,
    ArnetRig,
    make_handlers,
)

from nuuops_sim.config.delay_arnet_output_fault import MAX_ARNET_DELAY_MS
from nuuops_sim.protocol import ArnetCredentials, ArnetPayloadReader, ArnetServer
from nuuops_sim.protocol.arnet_outbox import MAX_HELD_PACKET_COUNT

TICK_S = 0.1
TICK_MS = 100
LASER_2_CURRENT = 1253
FULL_SCAN_POINT_COUNT = 541
FULL_SCAN_BYTE_COUNT = 4 + 8 * FULL_SCAN_POINT_COUNT


@dataclass
class MovingScanRig(ArnetRig):
    """A rig whose Laser_1 scan is new on each step, as a laser with noise is."""

    laser_1_points: list[tuple[int, int]]

    def step(self) -> None:
        """One server step with a new scan. The x of the scan counts the steps."""
        self.laser_1_points[0] = (self.laser_1_points[0][0] + 1, 0)
        self.server.step(TICK_S)


@asynccontextmanager
async def started_rig() -> AsyncIterator[MovingScanRig]:
    points = [(0, 0)]
    range_devices = FakeRangeDevicePort({"Laser_1": points, "Laser_2": [(1, 1)]})
    server = ArnetServer(
        LOOPBACK_HOST,
        ANY_FREE_PORT,
        ArnetCredentials(USERNAME, PASSWORD),
        make_handlers(range_devices),
    )
    await server.start()
    try:
        yield MovingScanRig(server, range_devices, points)
    finally:
        await server.stop()


def _scan_x(payload: bytes) -> int:
    reader = ArnetPayloadReader(payload)
    reader.u32()
    return reader.i32()


def test_repeat_scan_reply_gives_one_equal_pair_and_then_a_new_scan() -> None:
    async def scenario() -> None:
        async with started_rig() as rig:
            client = await rig.connect_logged_in()
            await client.request(LASER_1_CURRENT, 100)
            await rig.settle()
            rig.step()
            rig.server.repeat_scan_reply("Laser_1", 1)
            rig.step()
            rig.step()

            assert [_scan_x((await client.read()).payload) for _ in range(3)] == [1, 1, 3]

    run_scenario(scenario)


def test_repeat_scan_reply_leaves_the_other_requests_and_one_shot_replies_new() -> None:
    async def scenario() -> None:
        async with started_rig() as rig:
            client = await rig.connect_logged_in()
            await client.request(LASER_1_CURRENT, 100)
            await rig.settle()
            rig.step()
            await client.read()
            rig.server.repeat_scan_reply("Laser_1", 1)
            rig.step()
            await client.read()

            # The fault is a stale reply on the subscription. The sensor has the new scan.
            await client.send(LASER_1_CURRENT)
            assert _scan_x((await client.read()).payload) == 2
            await client.send(UPDATE_NUMBERS)
            assert (await client.read()).command == UPDATE_NUMBERS

    run_scenario(scenario)


def test_repeat_scan_reply_for_a_laser_with_no_request_is_an_error() -> None:
    async def scenario() -> None:
        async with started_rig() as rig:
            with pytest.raises(KeyError, match="Laser_9Current"):
                rig.server.repeat_scan_reply("Laser_9", 1)

    run_scenario(scenario)


def test_delay_output_gives_silence_and_then_the_held_scans_in_order() -> None:
    async def scenario() -> None:
        async with started_rig() as rig:
            client = await rig.connect_logged_in()
            await client.request(LASER_1_CURRENT, 100)
            await rig.settle()
            rig.step()
            assert _scan_x((await client.read()).payload) == 1

            rig.server.delay_output(delay_ms=300, duration_s=0.1)
            for _ in range(3):
                rig.step()
            assert await client.is_silent()

            rig.step()

            # Each held packet is the scan of its own tick, not a copy of the last one.
            assert [_scan_x((await client.read()).payload) for _ in range(4)] == [2, 3, 4, 5]
            assert await client.is_silent()

    run_scenario(scenario)


def test_delay_output_holds_the_catalog_of_a_client_that_logs_in_in_the_window() -> None:
    async def scenario() -> None:
        async with started_rig() as rig:
            rig.server.delay_output(delay_ms=100, duration_s=1.0)
            client = await rig.connect()
            await client.send_login()

            # The login reply is not held. The catalog is.
            await client.read()
            assert await client.is_silent()

            rig.step()
            await client.read()

    run_scenario(scenario)


def test_client_with_too_many_held_packets_is_disconnected() -> None:
    # The hold queue is bounded: a long delay must not grow the memory of the sim.
    async def scenario() -> None:
        async with started_rig() as rig:
            client = await rig.connect_logged_in()
            await client.request(LASER_1_CURRENT, 100)
            await rig.settle()
            rig.server.delay_output(delay_ms=MAX_ARNET_DELAY_MS, duration_s=1000.0)

            # The sim does not send this many packets in 10 s, so the test asks for them.
            for _ in range(MAX_HELD_PACKET_COUNT + 1):
                await client.send(UPDATE_NUMBERS)

            assert await client.is_closed_by_server()

    run_scenario(scenario)


def test_longest_delay_with_full_scans_of_two_lasers_does_not_drop_the_client() -> None:
    # The burst after a 10 s delay is 200 full scans (about 870 kB), written in one step.
    # It must stay below the unsent data bound of a session, or the fault kills its client.
    async def scenario() -> None:
        full_scan = [(index, index) for index in range(FULL_SCAN_POINT_COUNT)]
        range_devices = FakeRangeDevicePort({"Laser_1": full_scan, "Laser_2": full_scan})
        server = ArnetServer(
            LOOPBACK_HOST,
            ANY_FREE_PORT,
            ArnetCredentials(USERNAME, PASSWORD),
            make_handlers(range_devices),
        )
        await server.start()
        try:
            rig = ArnetRig(server, range_devices)
            client = await rig.connect_logged_in()
            await client.request(LASER_1_CURRENT, 100)
            await client.request(LASER_2_CURRENT, 100)
            await rig.settle()
            server.delay_output(delay_ms=MAX_ARNET_DELAY_MS, duration_s=TICK_S)

            tick_count = MAX_ARNET_DELAY_MS // TICK_MS + 1
            for _ in range(tick_count):
                server.step(TICK_S)

            for _ in range(2 * tick_count):
                assert len((await client.read()).payload) == FULL_SCAN_BYTE_COUNT
        finally:
            await server.stop()

    run_scenario(scenario)
