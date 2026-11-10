import json

from nuuops_sim.model.robot_telemetry import RobotTelemetry
from nuuops_sim.protocol.arcl_line_formatter import ArclLineFormatter

PERCENT_PER_FRACTION = 100.0
# Compact JSON, as the robot bridge sends.
_JSON_SEPARATORS = (",", ":")


class MqttPayloadBuilder:
    """Builds the JSON payloads of the robot telemetry topics, in the fields NuuOps reads.

    The status and temperature values reuse the ARCL wording, so both channels agree. The real
    bridge payloads are not recorded yet, so the status words and the score text are assumed.
    """

    def __init__(self, formatter: ArclLineFormatter) -> None:
        self._formatter = formatter

    def pose(self, telemetry: RobotTelemetry, upd_ms: int) -> bytes:
        pose = telemetry.pose
        return self._encode(
            {
                "upd": upd_ms,
                "x": round(pose.x_mm),
                "y": round(pose.y_mm),
                "th": round(pose.heading_deg),
            }
        )

    def status(self, telemetry: RobotTelemetry, upd_ms: int) -> bytes:
        return self._encode(
            {
                "upd": upd_ms,
                "status": self._formatter.status_text(telemetry),
                "state_of_charge": round(telemetry.state_of_charge_percent, 1),
                "temperature": self._formatter.temperature_reading(telemetry),
            }
        )

    def localization_score(self, telemetry: RobotTelemetry, upd_ms: int) -> bytes:
        # The data store sends a percent as text, for example "47" (NuuOps
        # LocalizationScorePayload). Whole percent is assumed.
        percent = round(telemetry.localization_score * PERCENT_PER_FRACTION)
        return self._encode({"upd": upd_ms, "value": str(percent)})

    def _encode(self, payload: dict[str, object]) -> bytes:
        return json.dumps(payload, separators=_JSON_SEPARATORS).encode()
