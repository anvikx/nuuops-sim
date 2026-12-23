import logging
from collections.abc import Mapping

from nuuops_sim.protocol import arnet_commands
from nuuops_sim.protocol.arnet_catalog import ArnetCatalog
from nuuops_sim.protocol.arnet_login import ArnetLogin
from nuuops_sim.protocol.arnet_login_result import ArnetLoginResult
from nuuops_sim.protocol.arnet_outbox import ArnetOutbox
from nuuops_sim.protocol.arnet_packet import ArnetPacket
from nuuops_sim.protocol.arnet_packet_error import ArnetPacketError
from nuuops_sim.protocol.arnet_packet_stream import ArnetPacketStream
from nuuops_sim.protocol.arnet_payload_reader import ArnetPayloadReader
from nuuops_sim.protocol.arnet_request_handler import ArnetRequestHandler
from nuuops_sim.protocol.arnet_subscriptions import ArnetSubscriptions

_LOG = logging.getLogger(__name__)


class ArnetSession:
    """One ArNetworking client: login, the catalog, then one-shot and periodic requests.

    A one-shot request is answered at once. The tick loop does not yield inside a tick, so
    the reply reads the state of one whole tick. Periodic replies go out in send_due.
    Each packet after the login goes through the outbox, so the output delay fault holds
    the catalog and the replies. The login packets are never held.
    """

    def __init__(
        self,
        session_id: str,
        stream: ArnetPacketStream,
        outbox: ArnetOutbox,
        login: ArnetLogin,
        catalog: ArnetCatalog,
        handlers_by_command: Mapping[int, ArnetRequestHandler],
    ) -> None:
        self.session_id = session_id
        self._stream = stream
        self._outbox = outbox
        self._login = login
        self._catalog = catalog
        self._handlers_by_command = handlers_by_command
        self._subscriptions = ArnetSubscriptions()
        self._is_logged_in = False

    @property
    def is_logged_in(self) -> bool:
        return self._is_logged_in

    async def run(self) -> None:
        """Serve until the client leaves or breaks the protocol. Never raises."""
        try:
            await self._serve()
        except ArnetPacketError as error:
            _LOG.warning("ArNetworking %s closed, bad packet: %s", self.session_id, error)
        except ConnectionError:
            reason = "slow client" if self._stream.has_overflowed else "client disconnected"
            _LOG.info("ArNetworking %s ended: %s", self.session_id, reason)
        finally:
            self._is_logged_in = False
            await self._stream.close()

    def send_due(self, dt_s: float) -> None:
        """Send each periodic reply that is due after dt_s more of virtual time."""
        if not self._is_logged_in:
            return

        for command, payload in self._subscriptions.advance(dt_s, self._reply_payload):
            self._outbox.send(ArnetPacket(command, payload))
        self._outbox.release_due()

    def repeat_replies(self, command: int, count: int) -> None:
        """Fault: the next count timed replies of command repeat the last one sent."""
        self._subscriptions.repeat_next(command, count)

    async def _serve(self) -> None:
        login_result = await self._login.run(self._stream)
        if login_result is not ArnetLoginResult.ACCEPTED:
            _LOG.warning("ArNetworking %s login failed: %s", self.session_id, login_result.value)
            return

        for packet in self._catalog.packets():
            self._outbox.send(packet)
        self._is_logged_in = True
        _LOG.info("ArNetworking %s logged in", self.session_id)

        while (request := await self._stream.read_packet()) is not None:
            self._handle(request)
        _LOG.info("ArNetworking %s ended: client disconnected", self.session_id)

    def _handle(self, packet: ArnetPacket) -> None:
        if packet.command == arnet_commands.CLIENT_REQUEST:
            reader = ArnetPayloadReader(packet.payload)
            command = reader.u16()
            interval_ms = reader.i32()
            if self._is_served(command):
                self._subscriptions.request(command, interval_ms)
            return
        if packet.command == arnet_commands.CLIENT_REQUEST_STOP:
            self._subscriptions.stop(ArnetPayloadReader(packet.payload).u16())
            return
        if self._is_served(packet.command) and not packet.payload:
            self._outbox.send(ArnetPacket(packet.command, self._reply_payload(packet.command)))
            return

        # Assumed: no robot reply to an unknown request or to a request with arguments is on
        # record. The sim sends nothing.
        _LOG.debug(
            "ArNetworking %s sent command %d with %d payload bytes, ignored",
            self.session_id,
            packet.command,
            len(packet.payload),
        )

    def _is_served(self, command: int) -> bool:
        if command in self._handlers_by_command:
            return True

        _LOG.debug("ArNetworking %s asked for unknown request %d", self.session_id, command)
        return False

    def _reply_payload(self, command: int) -> bytes:
        return self._handlers_by_command[command].reply_payload()
