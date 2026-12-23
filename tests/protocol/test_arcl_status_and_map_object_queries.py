import re
from dataclasses import replace

import pytest
from arcl_rig import (
    FakeNavigationPort,
    FakeRangeDevicePort,
    FakeTelemetryPort,
    make_telemetry,
    make_world,
    run_scenario,
    started_server,
)

from nuuops_sim.model.robot_activity import RobotActivity
from nuuops_sim.protocol import (
    ArclCommandExecutor,
    ArclCommandParser,
    ArclLineFormatter,
    MalformedCommand,
    MapObjectInfoCommand,
    OneLineStatusCommand,
    command_words,
)

# NuuOps sends oneLineStatus at ArclBridge.java:361 and mapObjectInfo at :429. The two patterns
# below are Python ports of ArclResponseParser.java:34-38 and :186-193, so wording drift fails.
ONE_LINE_STATUS_PATTERN = re.compile(
    r"Status:\s+(.+?)\s+(BatteryVoltage|StateOfCharge):\s+([\d.]+)\s+"
    r"Location:\s+(-?\d+)\s+(-?\d+)\s+(-?\d+)"
    r"(?:\s+LocalizationScore:\s+([\d.]+))?\s+"
    r"Temperature:\s+(-?[\d.]+)"
)
MAP_OBJECT_INFO_PATTERN = re.compile(r'MapObjectInfo:\s+"([^"]*)"\s+(\S+)\s+"([^"]*)"')
MAP_OBJECT_COORDINATES_PATTERN = re.compile(
    r'MapObjectInfoCoord:\s+"[^"]*"\s+(-?\d+)\s+(-?\d+)\s+(-?[\d.]+)'
)


def test_parser_reads_both_words_in_any_case() -> None:
    parser = ArclCommandParser()
    assert parser.parse("oneLineStatus") == OneLineStatusCommand("oneLineStatus")
    assert parser.parse("MAPOBJECTINFO Stage") == MapObjectInfoCommand(
        "MAPOBJECTINFO Stage", "Stage"
    )


def test_parser_strips_quotes_that_nuuops_adds_around_a_spaced_name() -> None:
    command = ArclCommandParser().parse('mapObjectInfo "Infront Of Dock"')
    assert command == MapObjectInfoCommand('mapObjectInfo "Infront Of Dock"', "Infront Of Dock")


def test_parser_rejects_bad_arguments() -> None:
    parser = ArclCommandParser()
    assert isinstance(parser.parse("oneLineStatus now"), MalformedCommand)
    assert isinstance(parser.parse("mapObjectInfo"), MalformedCommand)


def test_login_command_list_names_both_words() -> None:
    assert command_words.ONE_LINE_STATUS in command_words.ALL
    assert command_words.MAP_OBJECT_INFO in command_words.ALL


async def reply_to(line: str, line_count: int) -> list[str]:
    telemetry = replace(
        make_telemetry(),
        activity=RobotActivity.GOING_TO_GOAL,
        activity_target_name="Stage",
    )
    async with started_server() as rig:
        client = await rig.connect_logged_in()
        ArclCommandExecutor(
            FakeNavigationPort(set(), set()),
            FakeTelemetryPort(telemetry),
            make_world(),
            FakeRangeDevicePort(),
            rig.server,
            ArclLineFormatter(),
        ).execute("arcl-1", ArclCommandParser().parse(line))
        rig.server.flush(0)
        return await client.read_lines(line_count)


def test_one_line_status_reply_is_one_line_nuuops_can_parse() -> None:
    async def scenario() -> None:
        lines = await reply_to("oneLineStatus", 1)
        assert lines == [
            "Status: Going to Stage StateOfCharge: 80.0 Location: 1000 2000 90 Temperature: 30"
        ]
        match = ONE_LINE_STATUS_PATTERN.search(lines[0])
        assert match is not None
        assert match.group(1) == "Going to Stage"
        assert match.group(2) == "StateOfCharge"
        assert match.group(3) == "80.0"
        assert match.group(4, 5, 6) == ("1000", "2000", "90")
        assert match.group(8) == "30"

    run_scenario(scenario)


def test_one_line_status_without_sensor_reports_minus_127() -> None:
    formatter = ArclLineFormatter()
    telemetry = replace(make_telemetry(), temperature_deg_c=None)
    line = formatter.format_one_line_status(telemetry)
    assert line.endswith("Temperature: -127")
    assert ONE_LINE_STATUS_PATTERN.search(line) is not None


def test_one_line_status_fields_equal_the_status_reply_fields() -> None:
    formatter = ArclLineFormatter()
    telemetry = make_telemetry()
    one_line = formatter.format_one_line_status(telemetry)
    for line in formatter.format_status(telemetry):
        if line.startswith(("StateOfCharge:", "Location:", "Temperature:", "Status:")):
            assert line in one_line


def test_map_object_info_reply_for_a_goal() -> None:
    async def scenario() -> None:
        lines = await reply_to('mapObjectInfo "Infront Of Dock"', 3)
        assert lines == [
            'MapObjectInfo: "Infront Of Dock" Goal ""',
            'MapObjectInfoCoord: "Infront Of Dock" 1000 2000 90.000',
            "End of MapObjectInfo",
        ]
        info = MAP_OBJECT_INFO_PATTERN.search(lines[0])
        coordinates = MAP_OBJECT_COORDINATES_PATTERN.search(lines[1])
        assert info is not None
        assert info.group(1, 2, 3) == ("Infront Of Dock", "Goal", "")
        assert coordinates is not None
        assert coordinates.group(1, 2, 3) == ("1000", "2000", "90.000")
        assert lines[2].startswith("End of MapObjectInfo")

    run_scenario(scenario)


@pytest.mark.parametrize("object_name", ["Nowhere", "stage"])
def test_map_object_info_unknown_name_is_a_command_error(object_name: str) -> None:
    async def scenario() -> None:
        lines = await reply_to(f"mapObjectInfo {object_name}", 1)
        assert lines == [f"CommandErrorDescription: unknown map object {object_name}"]

    run_scenario(scenario)
