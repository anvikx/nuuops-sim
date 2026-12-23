"""rangeDeviceGetCurrent over ARCL: parse, reply line, unknown device and login word list.

The reply layout is from the robot reply of 2026-11-04 (416 points, one line): two spaces
before each `x y` pair, whole mm, no end line. The raw text of that reply is not in the test
data, so the expected lines here are built from that rule.
"""

import numpy as np
from arcl_rig import (
    FakeNavigationPort,
    FakeRangeDevicePort,
    FakeTelemetryPort,
    make_telemetry,
    make_world,
    run_scenario,
    started_server,
)

from nuuops_sim.model import RangePoints
from nuuops_sim.protocol import (
    ArclCommandExecutor,
    ArclCommandParser,
    ArclLineFormatter,
    MalformedCommand,
    RangeDeviceCommand,
    command_words,
)

LASER_1_POINTS = [(1007, -42), (2310, 815), (-96, 4400)]
LASER_1_LINE = "RangeDeviceGetCurrent: Laser_1  1007 -42  2310 815  -96 4400"


def test_command_with_device_name_parses() -> None:
    command = ArclCommandParser().parse("rangeDeviceGetCurrent Laser_1")

    assert command == RangeDeviceCommand("rangeDeviceGetCurrent Laser_1", "Laser_1")


def test_command_without_device_name_is_malformed() -> None:
    command = ArclCommandParser().parse("rangeDeviceGetCurrent")

    assert command == MalformedCommand("rangeDeviceGetCurrent", "range device name missing")


def test_login_command_list_names_the_word() -> None:
    assert command_words.RANGE_DEVICE_GET_CURRENT in command_words.ALL


def test_a_client_that_polls_scans_does_not_fill_the_info_log() -> None:
    assert command_words.RANGE_DEVICE_GET_CURRENT in command_words.QUERIES


def test_points_are_one_line_with_two_spaces_before_each_pair() -> None:
    points = RangePoints("Laser_1", 0, np.array(LASER_1_POINTS, dtype=np.int64))

    assert ArclLineFormatter().range_device_points(points) == LASER_1_LINE


def test_scan_with_no_points_is_the_prefix_and_the_name() -> None:
    points = RangePoints("Laser_1", 0, np.empty((0, 2), dtype=np.int64))

    assert ArclLineFormatter().range_device_points(points) == "RangeDeviceGetCurrent: Laser_1"


async def reply_to(line: str) -> str:
    async with started_server() as rig:
        client = await rig.connect_logged_in()
        ArclCommandExecutor(
            FakeNavigationPort(set(), set()),
            FakeTelemetryPort(make_telemetry()),
            make_world(),
            FakeRangeDevicePort({"Laser_1": LASER_1_POINTS}),
            rig.server,
            ArclLineFormatter(),
        ).execute("arcl-1", ArclCommandParser().parse(line))
        rig.server.flush(0)
        return (await client.read_lines(1))[0]


def test_reply_carries_the_points_of_the_named_device() -> None:
    async def scenario() -> None:
        assert await reply_to("rangeDeviceGetCurrent Laser_1") == LASER_1_LINE

    run_scenario(scenario)


def test_unknown_device_is_a_command_error() -> None:
    async def scenario() -> None:
        reply = await reply_to("rangeDeviceGetCurrent Laser_9")

        assert reply == "CommandErrorDescription: unknown range device Laser_9"

    run_scenario(scenario)


def test_missing_device_name_is_a_command_error() -> None:
    async def scenario() -> None:
        reply = await reply_to("rangeDeviceGetCurrent")

        assert reply == "CommandErrorDescription: range device name missing"

    run_scenario(scenario)
