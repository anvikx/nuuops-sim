"""Shared test rig: a real ArnetServer on loopback and a scripted ArNetworking client."""

import asyncio
import hashlib
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from dataclasses import dataclass

from arcl_rig import (
    ANY_FREE_PORT,
    LOOPBACK_HOST,
    SILENCE_SECONDS,
    FakeRangeDevicePort,
    FakeTelemetryPort,
    make_telemetry,
)

from nuuops_sim.protocol import (
    ArnetCredentials,
    ArnetPacket,
    ArnetPacketStream,
    ArnetPayloadReader,
    ArnetPayloadWriter,
    ArnetServer,
    LaserCurrentHandler,
    LocStateHandler,
    UpdateNumbersHandler,
    arnet_commands,
)

USERNAME = "sim-user"
PASSWORD = "sim-secret"  # noqa: S105 (test value)
PROTOCOL_VERSION = "6MTX"
PASS_SCORE = 0.1
LASER_1_POINTS = [(1007, -42), (2310, 815), (-96, 4400)]
LASER_2_POINTS = [(300, 10)]
LASER_1_CURRENT = 1255
UPDATE_NUMBERS = 457
GET_LOC_STATE = 433
CATALOG_PACKET_COUNT = 4


@dataclass
class ArnetClient:
    """The client side of the protocol, as the reference client of the robot does it."""

    stream: ArnetPacketStream
    writer: asyncio.StreamWriter

    async def read(self) -> ArnetPacket:
        packet = await self.stream.read_packet()
        assert packet is not None, "the server closed the connection"
        return packet

    async def send(self, command: int, payload: bytes = b"") -> None:
        self.stream.send(ArnetPacket(command, payload))
        await self.writer.drain()

    async def send_login(
        self,
        username: str = USERNAME,
        password: str = PASSWORD,
        protocol_version: str = PROTOCOL_VERSION,
    ) -> ArnetPacket:
        """Answers the server introduction. Returns that introduction."""
        introduction = await self.read()
        reader = ArnetPayloadReader(introduction.payload)
        reader.text()
        reader.u16()
        reader.u32()
        reader.u32()
        salt = reader.text()

        writer = ArnetPayloadWriter()
        writer.u16(0)
        writer.text(username)
        writer.raw(hashlib.md5(f"{salt}{password}".encode(), usedforsecurity=False).digest())
        writer.text(protocol_version)
        writer.u8(0)
        await self.send(arnet_commands.CLIENT_INTRODUCTION, writer.to_bytes())
        await self.send(arnet_commands.CLIENT_TCP_ONLY)
        return introduction

    async def log_in(self) -> list[ArnetPacket]:
        """Logs in and returns the catalog packets."""
        await self.send_login()
        connected = await self.read()
        assert connected.command == arnet_commands.SERVER_CONNECTED
        return [await self.read() for _ in range(CATALOG_PACKET_COUNT)]

    async def request(self, command: int, interval_ms: int) -> None:
        writer = ArnetPayloadWriter()
        writer.u16(command)
        writer.i32(interval_ms)
        await self.send(arnet_commands.CLIENT_REQUEST, writer.to_bytes())

    async def request_stop(self, command: int) -> None:
        writer = ArnetPayloadWriter()
        writer.u16(command)
        await self.send(arnet_commands.CLIENT_REQUEST_STOP, writer.to_bytes())

    async def is_silent(self) -> bool:
        try:
            await asyncio.wait_for(self.stream.read_packet(), SILENCE_SECONDS)
        except TimeoutError:
            return True
        return False

    async def is_closed_by_server(self) -> bool:
        # An aborted socket reaches the peer as a reset, a closed one as end of stream.
        try:
            return await self.stream.read_packet() is None
        except ConnectionError:
            return True

    async def close(self) -> None:
        await self.stream.close()


@dataclass
class ArnetRig:
    server: ArnetServer
    range_devices: FakeRangeDevicePort

    async def connect(self) -> ArnetClient:
        reader, writer = await asyncio.open_connection(LOOPBACK_HOST, self.server.bound_port)
        return ArnetClient(ArnetPacketStream(reader, writer), writer)

    async def connect_logged_in(self) -> ArnetClient:
        client = await self.connect()
        await client.log_in()
        return client

    async def settle(self) -> None:
        """Lets the server tasks read what the clients sent."""
        await asyncio.sleep(SILENCE_SECONDS)


def make_handlers(
    range_devices: FakeRangeDevicePort,
) -> list[LaserCurrentHandler | UpdateNumbersHandler | LocStateHandler]:
    telemetry = FakeTelemetryPort(make_telemetry())
    return [
        LaserCurrentHandler(range_devices, "Laser_1"),
        LaserCurrentHandler(range_devices, "Laser_2"),
        UpdateNumbersHandler(telemetry),
        LocStateHandler(telemetry, PASS_SCORE),
    ]


@asynccontextmanager
async def started_arnet_server() -> AsyncIterator[ArnetRig]:
    range_devices = FakeRangeDevicePort({"Laser_1": LASER_1_POINTS, "Laser_2": LASER_2_POINTS})
    server = ArnetServer(
        LOOPBACK_HOST,
        ANY_FREE_PORT,
        ArnetCredentials(USERNAME, PASSWORD),
        make_handlers(range_devices),
    )
    await server.start()
    try:
        yield ArnetRig(server, range_devices)
    finally:
        await server.stop()
