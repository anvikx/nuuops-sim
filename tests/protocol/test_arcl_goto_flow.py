import asyncio

from arcl_rig import (
    FakeNavigationPort,
    FakeRangeDevicePort,
    FakeTelemetryPort,
    make_telemetry,
    make_world,
    run_scenario,
    started_server,
)

from nuuops_sim.event.arrived import Arrived
from nuuops_sim.event.going_to import GoingTo
from nuuops_sim.protocol import ArclCommandExecutor, ArclEventRelay, ArclLineFormatter
from nuuops_sim.runtime import CommandInbox

POLL_SECONDS = 0.01


def test_goto_over_tcp_ends_in_going_to_then_arrived() -> None:
    async def scenario() -> None:
        inbox = CommandInbox()
        async with started_server(inbox) as rig:
            client = await rig.connect_logged_in()
            navigation = FakeNavigationPort({"Stage"}, set())
            formatter = ArclLineFormatter()
            navigation.add_listener(ArclEventRelay(rig.server, formatter))
            executor = ArclCommandExecutor(
                navigation,
                FakeTelemetryPort(make_telemetry()),
                make_world(),
                FakeRangeDevicePort(),
                rig.server,
                formatter,
            )

            await client.send("goto Stage")
            queued_commands = inbox.drain()
            while not queued_commands:
                await asyncio.sleep(POLL_SECONDS)
                queued_commands = inbox.drain()

            # Tick step 3 runs the commands, the robot then reports, step 10 flushes.
            for queued in queued_commands:
                executor.execute(queued.session_id, queued.command)
            navigation.emit(GoingTo(stamp_us=0, goal_name="Stage"))
            navigation.emit(Arrived(stamp_us=1, goal_name="Stage"))
            rig.server.flush(100_000)

            assert navigation.calls == [("go_to_goal", ("Stage",))]
            assert await client.read_lines(2) == ["Going to Stage", "Arrived at Stage"]

    run_scenario(scenario)
