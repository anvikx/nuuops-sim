import pytest
from arcl_rig import (
    STAGE_POSE,
    Client,
    FakeNavigationPort,
    FakeRangeDevicePort,
    FakeTelemetryPort,
    Rig,
    make_telemetry,
    make_world,
    run_scenario,
    started_server,
)

from nuuops_sim.model import MoveTask
from nuuops_sim.model.patrol_mode import PatrolMode
from nuuops_sim.protocol import (
    ArclCommand,
    ArclCommandExecutor,
    ArclCommandParser,
    ArclLineFormatter,
)

SESSION_ID = "arcl-1"
STATUS_LINE_COUNT = 6


def build_executor(rig: Rig, navigation: FakeNavigationPort) -> ArclCommandExecutor:
    return ArclCommandExecutor(
        navigation,
        FakeTelemetryPort(make_telemetry()),
        make_world(),
        FakeRangeDevicePort(),
        rig.server,
        ArclLineFormatter(),
    )


def parse(line: str) -> ArclCommand:
    return ArclCommandParser().parse(line)


async def run_command(
    rig: Rig, navigation: FakeNavigationPort, line: str, reply_line_count: int
) -> tuple[Client, list[str]]:
    client = await rig.connect_logged_in()
    build_executor(rig, navigation).execute(SESSION_ID, parse(line))
    rig.server.flush(0)
    return client, await client.read_lines(reply_line_count)


def test_status_replies_with_status_lines() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            _, lines = await run_command(
                rig, FakeNavigationPort(set(), set()), "status", STATUS_LINE_COUNT
            )
            assert lines[:2] == ["ExtendedStatusForHumans: Stopped", "Status: Stopped"]
            assert lines[3] == "Location: 1000 2000 90"

    run_scenario(scenario)


def test_get_goals_replies_from_world_model() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            _, lines = await run_command(rig, FakeNavigationPort(set(), set()), "getGoals", 3)
            assert lines == ["Goal: Stage", "Goal: Infront Of Dock", "End of goals"]

    run_scenario(scenario)


def test_get_routes_replies_from_world_model() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            _, lines = await run_command(rig, FakeNavigationPort(set(), set()), "getRoutes", 3)
            assert lines == ["Routes", "Route: Loop", "End of routes"]

    run_scenario(scenario)


def test_unknown_goal_replies_with_failed_going_to_goal_and_starts_nothing() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            navigation = FakeNavigationPort({"Stage"}, set())
            _, lines = await run_command(rig, navigation, "goto Nowhere", 1)
            assert lines == ["Error: Failed going to goal Nowhere"]
            assert navigation.calls == []

    run_scenario(scenario)


def test_unknown_route_replies_with_command_error() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            _, lines = await run_command(rig, FakeNavigationPort(set(), {"Loop"}), "patrol Nope", 1)
            assert lines == ["CommandErrorDescription: unknown route Nope"]

    run_scenario(scenario)


def test_unknown_command_replies_unknown_command() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            _, lines = await run_command(rig, FakeNavigationPort(set(), set()), "frobnicate", 1)
            assert lines == ["Unknown command"]

    run_scenario(scenario)


def test_malformed_command_replies_with_reason() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            _, lines = await run_command(rig, FakeNavigationPort(set(), set()), "gotoPoint 1 2", 1)
            assert lines == ["CommandErrorDescription: expected x_mm y_mm heading_deg"]

    run_scenario(scenario)


@pytest.mark.parametrize(
    ("line", "expected_call"),
    [
        ("goto Stage", ("go_to_goal", ("Stage",))),
        ("gotoPoint 1000 2000 90", ("go_to_point", (STAGE_POSE,))),
        ("patrol Loop", ("patrol", ("Loop", PatrolMode.REPEATED))),
        ("patrolOnce Loop", ("patrol", ("Loop", PatrolMode.ONCE))),
        ("dock", ("dock", ())),
        ("undock", ("undock", ())),
        ("stop", ("stop", ())),
    ],
)
def test_motion_commands_call_the_port_and_send_no_echo(
    line: str, expected_call: tuple[str, tuple[object, ...]]
) -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            navigation = FakeNavigationPort({"Stage"}, {"Loop"})
            client = await rig.connect_logged_in()
            build_executor(rig, navigation).execute(SESSION_ID, parse(line))
            rig.server.flush(0)
            assert navigation.calls == [expected_call]
            assert await client.is_silent()

    run_scenario(scenario)


def test_empty_line_sends_nothing() -> None:
    async def scenario() -> None:
        async with started_server() as rig:
            client = await rig.connect_logged_in()
            build_executor(rig, FakeNavigationPort(set(), set())).execute(SESSION_ID, parse(""))
            rig.server.flush(0)
            assert await client.is_silent()

    run_scenario(scenario)


def test_do_task_calls_the_port_and_sends_no_echo() -> None:
    # "Will do task" follows the Interrupted line of a cut off activity, so the port pushes it.
    async def scenario() -> None:
        async with started_server() as rig:
            navigation = FakeNavigationPort(set(), set())
            client = await rig.connect_logged_in()
            build_executor(rig, navigation).execute(SESSION_ID, parse("doTask move 500"))
            rig.server.flush(0)
            assert navigation.calls == [("do_task", (MoveTask("move 500", 500),))]
            assert await client.is_silent()

    run_scenario(scenario)


def test_unknown_task_replies_with_the_robot_error_pair() -> None:
    # Omron expert, robot reply 2026-11-11.
    async def scenario() -> None:
        async with started_server() as rig:
            navigation = FakeNavigationPort(set(), set())
            _, lines = await run_command(rig, navigation, "doTask zz", 2)
            assert lines == [
                "CommandError: doTask zz",
                "CommandErrorDescription: There was no task with name zz",
            ]
            assert navigation.calls == []

    run_scenario(scenario)
