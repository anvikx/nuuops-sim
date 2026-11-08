import asyncio
from collections.abc import AsyncIterator, Awaitable, Callable
from contextlib import asynccontextmanager
from dataclasses import dataclass

from nuuops_sim.protocol import (
    ArclCommand,
    ArclCommandSink,
    ArclServer,
    ArclSessionEnd,
    StopCommand,
)

PASSWORD = "secret"  # noqa: S105 (test value)
LOOPBACK_HOST = "127.0.0.1"
ANY_FREE_PORT = 0
TIMEOUT_SECONDS = 2.0


class QueueSink(ArclCommandSink):
    def __init__(self) -> None:
        self.received: asyncio.Queue[tuple[str, ArclCommand]] = asyncio.Queue()

    def submit(self, session_id: str, command: ArclCommand) -> None:
        self.received.put_nowait((session_id, command))


@dataclass
class Client:
    reader: asyncio.StreamReader
    writer: asyncio.StreamWriter

    async def read_line(self) -> str:
        return (await self.reader.readline()).decode("ascii")

    async def log_in(self) -> None:
        await self.read_line()
        self.writer.write(f"{PASSWORD}\r\n".encode("ascii"))
        line = ""
        while not line.startswith("End of commands"):
            line = await self.read_line()


@dataclass
class Rig:
    server: ArclServer
    sink: QueueSink
    ends: asyncio.Queue[tuple[str, ArclSessionEnd]]

    async def connect(self) -> Client:
        reader, writer = await asyncio.open_connection(LOOPBACK_HOST, self.server.bound_port)
        return Client(reader, writer)

    async def connect_logged_in(self) -> Client:
        client = await self.connect()
        await client.log_in()
        return client


@asynccontextmanager
async def started_server() -> AsyncIterator[Rig]:
    sink = QueueSink()
    ends: asyncio.Queue[tuple[str, ArclSessionEnd]] = asyncio.Queue()
    server = ArclServer(
        LOOPBACK_HOST, ANY_FREE_PORT, PASSWORD, sink, lambda *end: ends.put_nowait(end)
    )
    await server.start()
    try:
        yield Rig(server, sink, ends)
    finally:
        await server.stop()


def run_scenario(scenario: Callable[[], Awaitable[None]]) -> None:
    asyncio.run(asyncio.wait_for(scenario(), TIMEOUT_SECONDS))


def test_two_clients_both_receive_broadcast() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            first = await rig.connect_logged_in()
            second = await rig.connect_logged_in()
            rig.server.broadcast("Arrived at Stage")
            assert await first.read_line() == "Arrived at Stage\r\n"
            assert await second.read_line() == "Arrived at Stage\r\n"

    run_scenario(scenario)


def test_send_to_reaches_only_its_session() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            first = await rig.connect_logged_in()
            second = await rig.connect_logged_in()
            rig.server.send_to("arcl-2", "reply")
            rig.server.broadcast("marker")
            assert await second.read_line() == "reply\r\n"
            assert await first.read_line() == "marker\r\n"

    run_scenario(scenario)


def test_send_to_unknown_session_is_dropped() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            rig.server.send_to("arcl-99", "reply")

    run_scenario(scenario)


def test_client_at_password_prompt_gets_no_broadcast() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            waiting = await rig.connect()
            assert await waiting.read_line() == "Enter password:\r\n"
            member = await rig.connect_logged_in()
            rig.server.broadcast("Arrived at Stage")
            assert await member.read_line() == "Arrived at Stage\r\n"
            waiting.writer.write(f"{PASSWORD}\r\n".encode("ascii"))
            assert (await waiting.read_line()).startswith("Welcome")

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
            assert await stayer.read_line() == "Arrived at Stage\r\n"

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
            first.writer.write(b"stop\r\n")
            second.writer.write(b"stop\r\n")
            received = [await rig.sink.received.get(), await rig.sink.received.get()]
            assert {session_id for session_id, _ in received} == {"arcl-1", "arcl-2"}
            assert all(isinstance(command, StopCommand) for _, command in received)

    run_scenario(scenario)
