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

from nuuops_sim.model.e_stop_state import EStopState
from nuuops_sim.protocol import (
    ArclCommandExecutor,
    ArclCommandParser,
    ArclLineFormatter,
    GetFaultsCommand,
    MalformedCommand,
    QueryMotorsCommand,
    command_words,
)

# Command words and reply formats: NuuOps ArclBridge.java:401 and :408, vault arcl_commands.md
# lines 739-780. NuuOps sends faultsGet, not queryFaults, and never sends cancel, patrolResume,
# doTask, say, play or the queue commands, so those have no parser entry.


def test_parser_reads_both_words_in_any_case() -> None:
    parser = ArclCommandParser()
    assert parser.parse("queryMotors") == QueryMotorsCommand("queryMotors")
    assert parser.parse("FAULTSGET") == GetFaultsCommand("FAULTSGET")


def test_parser_rejects_arguments() -> None:
    assert isinstance(ArclCommandParser().parse("faultsGet now"), MalformedCommand)


def test_login_command_list_names_both_words() -> None:
    assert command_words.QUERY_MOTORS in command_words.ALL
    assert command_words.GET_FAULTS in command_words.ALL


async def reply_to(line: str, e_stop_state: EStopState, fault_names: tuple[str, ...]) -> list[str]:
    telemetry = replace(make_telemetry(), e_stop_state=e_stop_state, active_fault_names=fault_names)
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
        line_count = 1 if line == "queryMotors" else len(fault_names) + 1
        return await client.read_lines(line_count)


@pytest.mark.parametrize(
    ("e_stop_state", "expected_line"),
    [
        (EStopState.RELEASED, "Motors enabled"),
        (EStopState.PRESSED, "EStop pressed"),
    ],
)
def test_query_motors_reply(e_stop_state: EStopState, expected_line: str) -> None:
    async def scenario() -> None:
        assert await reply_to("queryMotors", e_stop_state, ()) == [expected_line]

    run_scenario(scenario)


def test_faults_get_without_faults_sends_only_the_terminator() -> None:
    async def scenario() -> None:
        lines = await reply_to("faultsGet", EStopState.RELEASED, ())
        assert lines == ["End of FaultList"]

    run_scenario(scenario)


def test_faults_get_lists_each_active_fault_with_seven_fields() -> None:
    async def scenario() -> None:
        lines = await reply_to("faultsGet", EStopState.RELEASED, ("LaserLost", "BumperHit"))
        assert lines == [
            'FaultList: Fault_Application LaserLost "LaserLost" "LaserLost" false false true',
            'FaultList: Fault_Application BumperHit "BumperHit" "BumperHit" false false true',
            "End of FaultList",
        ]

    run_scenario(scenario)
