"""Reply payloads of the served requests, checked against payloads captured from the robot."""

from dataclasses import replace

from arcl_rig import FakeRangeDevicePort, FakeTelemetryPort, make_telemetry

from nuuops_sim.model.pose import Pose
from nuuops_sim.model.twist import Twist
from nuuops_sim.protocol import (
    ArnetPayloadReader,
    LaserCurrentHandler,
    LocStateHandler,
    UpdateNumbersHandler,
)

# The first three points of a Laser_1Current reply of the robot, with the count set to 3.
CAPTURED_SCAN_START_HEX = "0300000065cfffffdb2a0000"
CAPTURED_UPDATE_NUMBERS_HEX = "e303b3cdffffd0250000dbff00000000000027"
CAPTURED_LOST_LOC_STATE_HEX = "020000"
PASS_SCORE = 0.1


def _telemetry_port(**changes: object) -> FakeTelemetryPort:
    return FakeTelemetryPort(replace(make_telemetry(), **changes))  # type: ignore[arg-type]


def test_laser_reply_is_a_count_then_little_endian_xy_pairs() -> None:
    range_devices = FakeRangeDevicePort({"Laser_1": [(-12443, 10971), (70000, -70000)]})

    payload = LaserCurrentHandler(range_devices, "Laser_1").reply_payload()

    reader = ArnetPayloadReader(payload)
    assert reader.u32() == 2
    assert (reader.i32(), reader.i32()) == (-12443, 10971)
    assert (reader.i32(), reader.i32()) == (70000, -70000)
    assert reader.remaining_byte_count == 0
    assert payload[:12].hex() == "02000000" + CAPTURED_SCAN_START_HEX[8:]


def test_laser_reply_has_the_exact_size_the_scan_client_accepts() -> None:
    points = [(index, -index) for index in range(409)]
    range_devices = FakeRangeDevicePort({"Laser_1": points})

    payload = LaserCurrentHandler(range_devices, "Laser_1").reply_payload()

    # The robot reply with 409 points has 3276 bytes: 4 + 8 for each point.
    assert len(payload) == 3276


def test_scan_with_no_points_is_only_a_zero_count() -> None:
    range_devices = FakeRangeDevicePort({"Laser_2": []})

    assert LaserCurrentHandler(range_devices, "Laser_2").reply_payload() == bytes(4)


def test_laser_handler_name_is_the_catalog_name_of_its_device() -> None:
    assert LaserCurrentHandler(FakeRangeDevicePort(), "Laser_2").name == "Laser_2Current"


def test_update_numbers_reply_is_the_captured_payload_for_the_same_state() -> None:
    telemetry = _telemetry_port(
        pose=Pose(x_mm=-12877.2, y_mm=9680.4, heading_deg=-37.3),
        velocity=Twist(0.0, 0.0),
        state_of_charge_percent=99.5,
        temperature_deg_c=39.0,
    )

    payload = UpdateNumbersHandler(telemetry).reply_payload()

    assert payload.hex() == CAPTURED_UPDATE_NUMBERS_HEX


def test_update_numbers_reply_carries_both_speeds() -> None:
    telemetry = _telemetry_port(velocity=Twist(linear_mm_s=-250.4, angular_deg_s=12.6))

    reader = ArnetPayloadReader(UpdateNumbersHandler(telemetry).reply_payload())
    reader.raw(12)

    assert (reader.i16(), reader.i16(), reader.i16()) == (-250, 13, 0)


def test_missing_temperature_is_the_unknown_value_of_the_robot_catalog() -> None:
    telemetry = _telemetry_port(temperature_deg_c=None)

    payload = UpdateNumbersHandler(telemetry).reply_payload()

    assert ArnetPayloadReader(payload[-1:]).i8() == -128


def test_lost_robot_reply_is_the_captured_loc_state() -> None:
    telemetry = _telemetry_port(localization_score=0.0)

    payload = LocStateHandler(telemetry, PASS_SCORE).reply_payload()

    assert payload.hex() == CAPTURED_LOST_LOC_STATE_HEX


def test_localized_robot_reply_is_state_zero_with_the_score_in_thousandths() -> None:
    telemetry = _telemetry_port(localization_score=0.5)

    payload = LocStateHandler(telemetry, PASS_SCORE).reply_payload()

    assert payload.hex() == "00f401"


def test_score_at_the_pass_score_is_localized_and_just_below_is_lost() -> None:
    at_pass = LocStateHandler(_telemetry_port(localization_score=0.1), PASS_SCORE)
    below_pass = LocStateHandler(_telemetry_port(localization_score=0.099), PASS_SCORE)

    assert at_pass.reply_payload()[0] == 0
    assert below_pass.reply_payload()[0] == 2
