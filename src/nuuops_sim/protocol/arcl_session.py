import asyncio
import logging

from nuuops_sim.protocol import arcl_line_prefixes, command_words
from nuuops_sim.protocol.arcl_command_parser import ArclCommandParser
from nuuops_sim.protocol.arcl_command_sink import ArclCommandSink
from nuuops_sim.protocol.arcl_line_reader import DEFAULT_MAX_LINE_LENGTH_BYTES, ArclLineReader
from nuuops_sim.protocol.arcl_line_writer import ArclLineWriter
from nuuops_sim.protocol.arcl_session_end import ArclSessionEnd
from nuuops_sim.protocol.line_too_long_error import LineTooLongError

_LOG = logging.getLogger(__name__)

_COMMAND_LIST_LINES = tuple(
    f"{arcl_line_prefixes.COMMAND_LIST_ENTRY} {word}" for word in command_words.ALL
)


class ArclSession:
    """One client connection: password login, then lines in as commands, lines out by send_line."""

    def __init__(
        self,
        session_id: str,
        password: str,
        stream_reader: asyncio.StreamReader,
        stream_writer: asyncio.StreamWriter,
        command_sink: ArclCommandSink,
        max_line_length_bytes: int = DEFAULT_MAX_LINE_LENGTH_BYTES,
    ) -> None:
        if not password:
            msg = "password must not be empty: NuuOps then sends no password and login hangs"
            raise ValueError(msg)

        self.session_id = session_id
        self._password = password
        self._line_reader = ArclLineReader(stream_reader, max_line_length_bytes)
        self._line_writer = ArclLineWriter(stream_writer)
        self._command_sink = command_sink
        self._parser = ArclCommandParser()
        self._is_logged_in = False
        self._was_dropped = False

    @property
    def is_logged_in(self) -> bool:
        return self._is_logged_in

    def send_line(self, text: str) -> bool:
        return self._line_writer.send_line(text)

    def abort(self) -> None:
        # Flagged first: the abort surfaces in run() as a plain disconnect otherwise.
        self._was_dropped = True
        self._line_writer.abort()

    async def run(self) -> ArclSessionEnd:
        """Serve until the client leaves or breaks the protocol. Never raises."""
        try:
            return await self._serve()
        except LineTooLongError:
            return ArclSessionEnd.LINE_TOO_LONG
        except ConnectionError:
            return self._disconnect_reason()
        finally:
            await self._line_writer.close()

    async def _serve(self) -> ArclSessionEnd:
        login_end = await self._log_in()
        if login_end is not None:
            return login_end

        return await self._read_commands()

    def _disconnect_reason(self) -> ArclSessionEnd:
        if self._was_dropped:
            return ArclSessionEnd.CONNECTION_DROPPED
        if self._line_writer.has_overflowed:
            return ArclSessionEnd.SLOW_CLIENT

        return ArclSessionEnd.CLIENT_DISCONNECTED

    async def _log_in(self) -> ArclSessionEnd | None:
        self._line_writer.send_line(arcl_line_prefixes.PASSWORD_PROMPT)
        await self._line_writer.drain()
        password_line = await self._line_reader.read_line()
        if password_line is None:
            return ArclSessionEnd.CLIENT_DISCONNECTED

        if password_line != self._password:
            self._line_writer.send_line(arcl_line_prefixes.WRONG_PASSWORD)
            return ArclSessionEnd.BAD_PASSWORD

        self._is_logged_in = True
        self._send_command_list()
        await self._line_writer.drain()
        return None

    def _send_command_list(self) -> None:
        self._line_writer.send_line(arcl_line_prefixes.WELCOME)
        for entry in _COMMAND_LIST_LINES:
            self._line_writer.send_line(entry)
        self._line_writer.send_line(arcl_line_prefixes.END_OF_COMMANDS)

    async def _read_commands(self) -> ArclSessionEnd:
        while True:
            line = await self._line_reader.read_line()
            if line is None:
                return self._disconnect_reason()

            _LOG.log(_command_log_level(line), "ARCL %s < %s", self.session_id, line)

            # Unknown, malformed and empty lines go to the sink too. The tick loop answers
            # them, so every reply is ordered by virtual time with the other output.
            self._command_sink.submit(self.session_id, self._parser.parse(line))


def _command_log_level(line: str) -> int:
    """Polls log at DEBUG, so INFO shows the commands that change the robot."""
    words = line.split(maxsplit=1)
    is_query = bool(words) and words[0].lower() in command_words.QUERIES
    return logging.DEBUG if is_query else logging.INFO
