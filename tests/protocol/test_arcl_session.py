import asyncio
import logging
from collections.abc import AsyncIterator, Awaitable, Callable
from contextlib import asynccontextmanager
from dataclasses import dataclass, field

import pytest

from nuuops_sim.protocol import (
    ArclCommand,
    ArclCommandSink,
    ArclSession,
    ArclSessionEnd,
    GotoCommand,
    MalformedCommand,
)

PASSWORD = "secret"  # noqa: S105 (test value)
SESSION_ID = "session-1"
TIMEOUT_SECONDS = 2.0
SMALL_LINE_LIMIT_BYTES = 16


class QueueSink(ArclCommandSink):
    def __init__(self) -> None:
        self.received: asyncio.Queue[tuple[str, ArclCommand]] = asyncio.Queue()

    def submit(self, session_id: str, command: ArclCommand) -> None:
        self.received.put_nowait((session_id, command))


@dataclass
class Harness:
    sink: QueueSink
    client_reader: asyncio.StreamReader
    client_writer: asyncio.StreamWriter
    sessions: list[ArclSession] = field(default_factory=list)
    ends: asyncio.Queue[ArclSessionEnd] = field(default_factory=asyncio.Queue)

    async def read_line(self) -> str:
        return (await self.client_reader.readline()).decode("ascii")

    async def read_until_end_of_commands(self) -> list[str]:
        lines = []
        while not lines or not lines[-1].startswith("End of commands"):
            lines.append(await self.read_line())
        return lines

    async def log_in(self) -> None:
        await self.read_line()
        self.client_writer.write(f"{PASSWORD}\r\n".encode("ascii"))
        await self.read_until_end_of_commands()


@asynccontextmanager
async def connected(max_line_length_bytes: int = 4096) -> AsyncIterator[Harness]:
    sink = QueueSink()
    sessions: list[ArclSession] = []
    ends: asyncio.Queue[ArclSessionEnd] = asyncio.Queue()

    async def on_connect(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        session = ArclSession(SESSION_ID, PASSWORD, reader, writer, sink, max_line_length_bytes)
        sessions.append(session)
        ends.put_nowait(await session.run())

    server = await asyncio.start_server(on_connect, "127.0.0.1", 0)
    port = server.sockets[0].getsockname()[1]
    client_reader, client_writer = await asyncio.open_connection("127.0.0.1", port)
    try:
        yield Harness(sink, client_reader, client_writer, sessions, ends)
    finally:
        client_writer.close()
        server.close()


def run_scenario(scenario: Callable[[], Awaitable[None]]) -> None:
    asyncio.run(asyncio.wait_for(scenario(), TIMEOUT_SECONDS))


def test_good_password_gets_command_list_ending_in_end_of_commands() -> None:
    async def scenario() -> None:
        async with connected() as harness:
            assert await harness.read_line() == "Enter password:\r\n"
            harness.client_writer.write(f"{PASSWORD}\r\n".encode("ascii"))
            lines = await harness.read_until_end_of_commands()
            assert lines[0].startswith("Welcome")
            assert "Command: goto\r\n" in lines
            assert lines[-1] == "End of commands\r\n"

    run_scenario(scenario)


def test_session_is_logged_in_only_after_good_password() -> None:
    async def scenario() -> None:
        async with connected() as harness:
            await harness.read_line()
            assert not harness.sessions[0].is_logged_in
            harness.client_writer.write(f"{PASSWORD}\r\n".encode("ascii"))
            await harness.read_until_end_of_commands()
            assert harness.sessions[0].is_logged_in

    run_scenario(scenario)


def test_bad_password_gets_message_and_connection_closes() -> None:
    async def scenario() -> None:
        async with connected() as harness:
            await harness.read_line()
            harness.client_writer.write(b"nope\r\n")
            assert await harness.read_line() == "Wrong password\r\n"
            assert await harness.client_reader.read() == b""
            assert await harness.ends.get() is ArclSessionEnd.BAD_PASSWORD

    run_scenario(scenario)


def test_goto_line_reaches_sink_with_session_id() -> None:
    async def scenario() -> None:
        async with connected() as harness:
            await harness.log_in()
            harness.client_writer.write(b"goto Stage\r\n")
            session_id, command = await harness.sink.received.get()
            assert session_id == SESSION_ID
            assert command == GotoCommand("goto Stage", "Stage")

    run_scenario(scenario)


def test_line_split_across_writes_is_one_command() -> None:
    async def scenario() -> None:
        async with connected() as harness:
            await harness.log_in()
            harness.client_writer.write(b"goto St")
            await harness.client_writer.drain()
            harness.client_writer.write(b"age\n")
            _, command = await harness.sink.received.get()
            assert command == GotoCommand("goto Stage", "Stage")
            assert harness.sink.received.empty()

    run_scenario(scenario)


def test_send_line_ends_with_arcl_line_ending() -> None:
    async def scenario() -> None:
        async with connected() as harness:
            await harness.log_in()
            harness.sessions[0].send_line("Going to Stage")
            assert await harness.read_line() == "Going to Stage\r\n"

    run_scenario(scenario)


def test_client_disconnect_ends_session_cleanly() -> None:
    async def scenario() -> None:
        async with connected() as harness:
            await harness.log_in()
            harness.client_writer.close()
            assert await harness.ends.get() is ArclSessionEnd.CLIENT_DISCONNECTED

    run_scenario(scenario)


def test_unknown_and_empty_lines_still_reach_sink() -> None:
    async def scenario() -> None:
        async with connected() as harness:
            await harness.log_in()
            harness.client_writer.write(b"\r\ngoto\r\n")
            _, empty = await harness.sink.received.get()
            _, malformed = await harness.sink.received.get()
            assert empty.command_text == ""
            assert isinstance(malformed, MalformedCommand)

    run_scenario(scenario)


def test_overlong_line_closes_session() -> None:
    async def scenario() -> None:
        async with connected(SMALL_LINE_LIMIT_BYTES) as harness:
            await harness.log_in()
            harness.client_writer.write(b"x" * (SMALL_LINE_LIMIT_BYTES * 4))
            assert await harness.ends.get() is ArclSessionEnd.LINE_TOO_LONG
            assert harness.sink.received.empty()

    run_scenario(scenario)


def test_non_ascii_byte_does_not_crash_reader() -> None:
    async def scenario() -> None:
        async with connected() as harness:
            await harness.log_in()
            harness.client_writer.write(b"goto St\xe4ge\n")
            _, command = await harness.sink.received.get()
            assert isinstance(command, GotoCommand)

    run_scenario(scenario)


def test_client_that_never_reads_is_dropped_at_buffer_bound() -> None:
    # A client that stops reading must not grow the server's write buffer without bound.
    flood_line = "x" * 1000
    flood_line_count = 20_000

    async def scenario() -> None:
        async with connected() as harness:
            await harness.log_in()
            session = harness.sessions[0]
            for _ in range(flood_line_count):
                session.send_line(flood_line)
            assert await harness.ends.get() == ArclSessionEnd.SLOW_CLIENT

    run_scenario(scenario)


def test_empty_password_is_rejected() -> None:
    # NuuOps skips sending a password when its config has none, so a session that waits
    # for one would hang. Refuse the setup instead of deadlocking at login.
    async def scenario() -> None:
        reader = asyncio.StreamReader()
        with pytest.raises(ValueError, match="password"):
            ArclSession(SESSION_ID, "", reader, None, QueueSink())  # type: ignore[arg-type]

    run_scenario(scenario)


SESSION_LOGGER = "nuuops_sim.protocol.arcl_session"


def _log_command(caplog: pytest.LogCaptureFixture, line: bytes) -> None:
    caplog.set_level(logging.DEBUG, logger=SESSION_LOGGER)

    async def scenario() -> None:
        async with connected() as harness:
            await harness.log_in()
            harness.client_writer.write(line)
            await harness.sink.received.get()

    run_scenario(scenario)


def test_command_line_is_logged_and_the_password_is_not(caplog: pytest.LogCaptureFixture) -> None:
    _log_command(caplog, b"goto Stage\r\n")

    assert (SESSION_LOGGER, logging.INFO, "ARCL session-1 < goto Stage") in caplog.record_tuples
    assert PASSWORD not in caplog.text


def test_status_poll_is_logged_at_debug(caplog: pytest.LogCaptureFixture) -> None:
    # A client polls status many times a second, at INFO it hides the commands that move.
    _log_command(caplog, b"oneLineStatus\r\n")

    assert (SESSION_LOGGER, logging.DEBUG, "ARCL session-1 < oneLineStatus") in caplog.record_tuples
