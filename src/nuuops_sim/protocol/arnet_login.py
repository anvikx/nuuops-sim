import asyncio
import secrets
import string

from nuuops_sim.protocol import arnet_commands
from nuuops_sim.protocol.arnet_credentials import ArnetCredentials
from nuuops_sim.protocol.arnet_login_result import ArnetLoginResult
from nuuops_sim.protocol.arnet_packet import ArnetPacket
from nuuops_sim.protocol.arnet_packet_stream import ArnetPacketStream
from nuuops_sim.protocol.arnet_payload_reader import ArnetPayloadReader
from nuuops_sim.protocol.arnet_payload_writer import ArnetPayloadWriter

# Both texts are from the introduction packet of the robot.
SERVER_VERSION = "alpha"
PROTOCOL_VERSION = "6MTX"
# The robot salt has 13 characters. The character set is assumed.
SALT_LENGTH = 13
DIGEST_BYTE_COUNT = 16
LOGIN_TIMEOUT_S = 5.0

_SALT_CHARACTERS = string.ascii_letters + string.digits
_KEY_BIT_COUNT = 32

_REJECT_REASONS = {
    ArnetLoginResult.BAD_LOGIN: arnet_commands.REJECT_REASON_BAD_LOGIN,
    ArnetLoginResult.WRONG_PROTOCOL: arnet_commands.REJECT_REASON_WRONG_PROTOCOL,
}


class ArnetLogin:
    """The server side of the ArNetworking login on one connection.

    The server sends INTRODUCTION with a new salt. The client answers INTRODUCTION with its
    name and MD5(server key + salt + password), then TCP_ONLY. The server then sends CONNECTED
    or REJECTED. The password, the salt and the digest are never logged.
    """

    def __init__(
        self,
        credentials: ArnetCredentials,
        advertised_port: int,
        timeout_s: float = LOGIN_TIMEOUT_S,
    ) -> None:
        self._credentials = credentials
        self._advertised_port = advertised_port
        self._timeout_s = timeout_s

    async def run(self, stream: ArnetPacketStream) -> ArnetLoginResult:
        """Runs the login and sends CONNECTED or REJECTED. ACCEPTED means CONNECTED was sent.

        Raises ArnetPacketError for a frame or a field that breaks the format.
        """
        salt = "".join(secrets.choice(_SALT_CHARACTERS) for _ in range(SALT_LENGTH))
        stream.send(self._introduction(salt))

        try:
            async with asyncio.timeout(self._timeout_s):
                login_result = await self._check_client(stream, salt)
        except TimeoutError:
            return ArnetLoginResult.TIMED_OUT

        reject_reason = _REJECT_REASONS.get(login_result)
        if reject_reason is not None:
            stream.send(ArnetPacket(arnet_commands.SERVER_REJECTED, bytes([reject_reason])))
        if login_result is ArnetLoginResult.ACCEPTED:
            stream.send(ArnetPacket(arnet_commands.SERVER_CONNECTED))
        return login_result

    def _introduction(self, salt: str) -> ArnetPacket:
        writer = ArnetPayloadWriter()
        writer.text(SERVER_VERSION)
        # The robot sends its TCP port here (assumed rule, one capture). No UDP is served.
        writer.u16(self._advertised_port)
        # authKey and introKey: the meaning is unknown, so each connection gets new numbers.
        writer.u32(secrets.randbits(_KEY_BIT_COUNT))
        writer.u32(secrets.randbits(_KEY_BIT_COUNT))
        writer.text(salt)
        writer.text(PROTOCOL_VERSION)
        return ArnetPacket(arnet_commands.SERVER_INTRODUCTION, writer.to_bytes())

    async def _check_client(self, stream: ArnetPacketStream, salt: str) -> ArnetLoginResult:
        introduction = await stream.read_packet()
        if introduction is None or introduction.command != arnet_commands.CLIENT_INTRODUCTION:
            return ArnetLoginResult.CLIENT_LEFT

        reader = ArnetPayloadReader(introduction.payload)
        reader.u16()  # The UDP port of the client. The sim serves TCP only.
        username = reader.text()
        digest = reader.raw(DIGEST_BYTE_COUNT)
        protocol_version = reader.text()
        reader.u8()  # The enforce type. The meaning is unknown, the field must be there.

        if protocol_version != PROTOCOL_VERSION:
            return ArnetLoginResult.WRONG_PROTOCOL
        if not self._credentials.matches(username, salt, digest):
            return ArnetLoginResult.BAD_LOGIN

        tcp_only = await stream.read_packet()
        if tcp_only is None or tcp_only.command != arnet_commands.CLIENT_TCP_ONLY:
            return ArnetLoginResult.CLIENT_LEFT
        return ArnetLoginResult.ACCEPTED
