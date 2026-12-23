from dataclasses import replace

from arcl_rig import (
    FakeNavigationPort,
    FakeRangeDevicePort,
    FakeTelemetryPort,
    make_telemetry,
    make_world,
    run_scenario,
    started_server,
)

from nuuops_sim.model.charge_state import ChargeState
from nuuops_sim.model.docking_state import DockingState
from nuuops_sim.protocol import (
    ArclCommandExecutor,
    ArclCommandParser,
    ArclLineFormatter,
    MalformedCommand,
    QueryDockStatusCommand,
    command_words,
)

# ARCL manual 5.74 and vault arcl_commands.md:721-728. NuuOps does not send it.


def test_parser_reads_the_word_in_any_case() -> None:
    parser = ArclCommandParser()
    assert parser.parse("queryDockStatus") == QueryDockStatusCommand("queryDockStatus")
    assert parser.parse("QUERYDOCKSTATUS") == QueryDockStatusCommand("QUERYDOCKSTATUS")


def test_parser_rejects_arguments() -> None:
    assert isinstance(ArclCommandParser().parse("queryDockStatus now"), MalformedCommand)


def test_login_command_list_names_the_word() -> None:
    assert command_words.QUERY_DOCK_STATUS in command_words.ALL


async def reply_to_query(docking_state: DockingState, charge_state: ChargeState) -> list[str]:
    telemetry = replace(make_telemetry(), docking_state=docking_state, charge_state=charge_state)
    async with started_server() as rig:
        client = await rig.connect_logged_in()
        ArclCommandExecutor(
            FakeNavigationPort(set(), set()),
            FakeTelemetryPort(telemetry),
            make_world(),
            FakeRangeDevicePort(),
            rig.server,
            ArclLineFormatter(),
        ).execute("arcl-1", ArclCommandParser().parse("queryDockStatus"))
        rig.server.flush(0)
        return await client.read_lines(1)


def test_reply_is_one_docking_state_line() -> None:
    async def scenario() -> None:
        lines = await reply_to_query(DockingState.DOCKED, ChargeState.FLOAT)
        assert lines == ["DockingState: Docked ForcedState: Unforced ChargeState: Float"]

    run_scenario(scenario)
