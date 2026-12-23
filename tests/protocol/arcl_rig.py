"""Shared test rig: a real ArclServer on loopback, a scripted TCP client and port fakes."""

import asyncio
from collections.abc import AsyncIterator, Awaitable, Callable
from contextlib import asynccontextmanager
from dataclasses import dataclass, field

import numpy as np

from nuuops_sim.event.navigation_event import NavigationEvent
from nuuops_sim.event.navigation_event_listener import NavigationEventListener
from nuuops_sim.model.charge_state import ChargeState
from nuuops_sim.model.docking_state import DockingState
from nuuops_sim.model.e_stop_state import EStopState
from nuuops_sim.model.environment_reading import EnvironmentReading
from nuuops_sim.model.forced_docking_state import ForcedDockingState
from nuuops_sim.model.goal import Goal
from nuuops_sim.model.patrol_mode import PatrolMode
from nuuops_sim.model.pose import Pose
from nuuops_sim.model.range_points import RangePoints
from nuuops_sim.model.robot_activity import RobotActivity
from nuuops_sim.model.robot_task import RobotTask
from nuuops_sim.model.robot_telemetry import RobotTelemetry
from nuuops_sim.model.route import Route
from nuuops_sim.model.twist import Twist
from nuuops_sim.model.world_model import WorldModel
from nuuops_sim.port.navigation_port import NavigationPort
from nuuops_sim.port.range_device_port import RangeDevicePort
from nuuops_sim.port.telemetry_port import TelemetryPort
from nuuops_sim.protocol import (
    ArclCommand,
    ArclCommandSink,
    ArclLineListener,
    ArclServer,
    ArclSessionEnd,
)

PASSWORD = "secret"  # noqa: S105 (test value)
LOOPBACK_HOST = "127.0.0.1"
ANY_FREE_PORT = 0
TIMEOUT_SECONDS = 2.0
SILENCE_SECONDS = 0.1
STAGE_POSE = Pose(x_mm=1000.0, y_mm=2000.0, heading_deg=90.0)


class QueueSink(ArclCommandSink):
    def __init__(self) -> None:
        self.received: asyncio.Queue[tuple[str, ArclCommand]] = asyncio.Queue()

    def submit(self, session_id: str, command: ArclCommand) -> None:
        self.received.put_nowait((session_id, command))


class RecordingLineListener(ArclLineListener):
    def __init__(self) -> None:
        self.sent: list[tuple[int, str, str]] = []

    def on_line_sent(self, stamp_us: int, session_id: str, line: str) -> None:
        self.sent.append((stamp_us, session_id, line))

    def lines(self) -> list[str]:
        return [line for _, _, line in self.sent]


class FakeNavigationPort(NavigationPort):
    """Records calls and raises KeyError for names the world does not have."""

    def __init__(self, goal_names: set[str], route_names: set[str]) -> None:
        self._goal_names = goal_names
        self._route_names = route_names
        self.calls: list[tuple[str, tuple[object, ...]]] = []
        self.listeners: list[NavigationEventListener] = []

    def emit(self, event: NavigationEvent) -> None:
        for listener in self.listeners:
            listener.on_navigation_event(event)

    def go_to_goal(self, goal_name: str) -> None:
        if goal_name not in self._goal_names:
            raise KeyError(goal_name)
        self.calls.append(("go_to_goal", (goal_name,)))

    def go_to_point(self, target: Pose) -> None:
        self.calls.append(("go_to_point", (target,)))

    def patrol(self, route_name: str, mode: PatrolMode) -> None:
        if route_name not in self._route_names:
            raise KeyError(route_name)
        self.calls.append(("patrol", (route_name, mode)))

    def dock(self) -> None:
        self.calls.append(("dock", ()))

    def undock(self) -> None:
        self.calls.append(("undock", ()))

    def drive_velocity(self, twist: Twist) -> None:
        self.calls.append(("drive_velocity", (twist,)))

    def stop(self) -> None:
        self.calls.append(("stop", ()))

    def cancel(self) -> None:
        self.calls.append(("cancel", ()))

    def do_task(self, task: RobotTask) -> None:
        self.calls.append(("do_task", (task,)))

    def add_listener(self, listener: NavigationEventListener) -> None:
        self.listeners.append(listener)


class FakeTelemetryPort(TelemetryPort):
    def __init__(self, telemetry: RobotTelemetry) -> None:
        self._telemetry = telemetry

    def snapshot(self) -> RobotTelemetry:
        return self._telemetry


class FakeRangeDevicePort(RangeDevicePort):
    """Serves fixed map points per device name."""

    def __init__(self, points_by_device: dict[str, list[tuple[int, int]]] | None = None) -> None:
        self._points_by_device = points_by_device or {}

    def device_names(self) -> tuple[str, ...]:
        return tuple(self._points_by_device)

    def current_points(self, device_name: str) -> RangePoints:
        points = self._points_by_device[device_name]
        return RangePoints(device_name, 0, np.array(points, dtype=np.int64).reshape(-1, 2))


def make_telemetry() -> RobotTelemetry:
    return RobotTelemetry(
        pose=STAGE_POSE,
        velocity=Twist(0.0, 0.0),
        localization_score=0.5,
        state_of_charge_percent=80.0,
        temperature_deg_c=30.0,
        docking_state=DockingState.UNDOCKED,
        forced_docking_state=ForcedDockingState.UNFORCED,
        charge_state=ChargeState.NOT_CHARGING,
        e_stop_state=EStopState.RELEASED,
        activity=RobotActivity.IDLE,
        activity_target_name=None,
        active_fault_names=(),
        environment=EnvironmentReading(
            co2_ppm=420.0,
            temperature_deg_c=21.0,
            relative_humidity_percent=40.0,
            voc_index=100.0,
            sound_level_dba=45.0,
        ),
        is_environment_write_stopped=False,
    )


def make_world() -> WorldModel:
    return WorldModel(
        line_segments_mm=np.zeros((0, 4)),
        points_mm=np.zeros((0, 2)),
        goals=(Goal("Stage", STAGE_POSE), Goal("Infront Of Dock", STAGE_POSE)),
        docks=(),
        forbidden_areas=(),
        routes=(Route("Loop", ("Stage", "Infront Of Dock")),),
        min_corner_mm=(0.0, 0.0),
        max_corner_mm=(1.0, 1.0),
    )


@dataclass
class Client:
    reader: asyncio.StreamReader
    writer: asyncio.StreamWriter

    async def read_line(self) -> str:
        return (await self.reader.readline()).decode("ascii").rstrip("\r\n")

    async def read_lines(self, count: int) -> list[str]:
        return [await self.read_line() for _ in range(count)]

    async def send(self, text: str) -> None:
        self.writer.write(f"{text}\r\n".encode("ascii"))
        await self.writer.drain()

    async def log_in(self) -> None:
        await self.read_line()
        await self.send(PASSWORD)
        line = ""
        while line != "End of commands":
            line = await self.read_line()

    async def is_silent(self) -> bool:
        try:
            await asyncio.wait_for(self.reader.readline(), SILENCE_SECONDS)
        except TimeoutError:
            return True
        return False

    async def wait_for_close(self) -> None:
        # An aborted socket reaches the peer as a reset, a closed one as end of stream.
        try:
            await self.reader.read()
        except ConnectionError:
            return


@dataclass
class Rig:
    server: ArclServer
    sink: ArclCommandSink
    listener: RecordingLineListener
    ends: asyncio.Queue[tuple[str, ArclSessionEnd]] = field(default_factory=asyncio.Queue)

    async def connect(self) -> Client:
        reader, writer = await asyncio.open_connection(LOOPBACK_HOST, self.server.bound_port)
        return Client(reader, writer)

    async def connect_logged_in(self) -> Client:
        client = await self.connect()
        await client.log_in()
        return client


@asynccontextmanager
async def started_server(sink: ArclCommandSink | None = None) -> AsyncIterator[Rig]:
    sink = QueueSink() if sink is None else sink
    listener = RecordingLineListener()
    ends: asyncio.Queue[tuple[str, ArclSessionEnd]] = asyncio.Queue()
    server = ArclServer(
        LOOPBACK_HOST, ANY_FREE_PORT, PASSWORD, sink, lambda *end: ends.put_nowait(end)
    )
    server.add_line_listener(listener)
    await server.start()
    try:
        yield Rig(server, sink, listener, ends)
    finally:
        await server.stop()


def run_scenario(scenario: Callable[[], Awaitable[None]]) -> None:
    asyncio.run(asyncio.wait_for(scenario(), TIMEOUT_SECONDS))
