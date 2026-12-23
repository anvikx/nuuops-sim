from nuuops_sim.port.telemetry_port import TelemetryPort
from nuuops_sim.protocol.arnet_catalog import GET_LOC_STATE
from nuuops_sim.protocol.arnet_payload_writer import ArnetPayloadWriter

# State values from the catalog text of the robot.
STATE_INITIALIZED = 0
STATE_LOST = 2
SCORE_UNITS = 1000


class LocStateHandler:
    """Answers `getLocState`: u8 state, then u16 localization score times 1000.

    The state is "initialized" at or above the pass score of the map and "lost" below it.
    This rule is assumed: the one robot reply on record is state 2 with score 0.
    """

    def __init__(self, telemetry: TelemetryPort, pass_score: float) -> None:
        self._telemetry = telemetry
        self._pass_score = pass_score

    @property
    def name(self) -> str:
        return GET_LOC_STATE

    def reply_payload(self) -> bytes:
        score = self._telemetry.snapshot().localization_score
        writer = ArnetPayloadWriter()
        writer.u8(STATE_INITIALIZED if score >= self._pass_score else STATE_LOST)
        writer.u16(round(score * SCORE_UNITS))
        return writer.to_bytes()
