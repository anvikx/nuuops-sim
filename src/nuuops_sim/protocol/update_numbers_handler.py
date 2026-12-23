from nuuops_sim.port.telemetry_port import TelemetryPort
from nuuops_sim.protocol.arnet_catalog import UPDATE_NUMBERS
from nuuops_sim.protocol.arnet_payload_writer import ArnetPayloadWriter

BATTERY_TENTHS_PER_PERCENT = 10
# The catalog text of the robot says "-128 means unknown".
UNKNOWN_TEMPERATURE_DEG_C = -128
# The robot is a differential drive, so it has no sideways speed.
_LATERAL_VELOCITY_MM_S = 0


class UpdateNumbersHandler:
    """Answers `updateNumbers`: battery, pose, speeds and temperature in 19 bytes."""

    def __init__(self, telemetry: TelemetryPort) -> None:
        self._telemetry = telemetry

    @property
    def name(self) -> str:
        return UPDATE_NUMBERS

    def reply_payload(self) -> bytes:
        telemetry = self._telemetry.snapshot()
        temperature_deg_c = telemetry.temperature_deg_c
        writer = ArnetPayloadWriter()
        writer.i16(round(telemetry.state_of_charge_percent * BATTERY_TENTHS_PER_PERCENT))
        writer.i32(round(telemetry.pose.x_mm))
        writer.i32(round(telemetry.pose.y_mm))
        writer.i16(round(telemetry.pose.heading_deg))
        writer.i16(round(telemetry.velocity.linear_mm_s))
        writer.i16(round(telemetry.velocity.angular_deg_s))
        writer.i16(_LATERAL_VELOCITY_MM_S)
        writer.i8(
            UNKNOWN_TEMPERATURE_DEG_C if temperature_deg_c is None else round(temperature_deg_c)
        )
        return writer.to_bytes()
