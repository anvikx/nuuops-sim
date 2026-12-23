"""The whole sim with the ArNetworking server on: a client logs in and reads stepped scans."""

import asyncio
import dataclasses
import hashlib
import json
import socket
from pathlib import Path

import pytest
from http_client import request

from nuuops_sim.app.run_mode import RunMode
from nuuops_sim.app.sim_application import SimApplication
from nuuops_sim.app.sim_options import SimOptions
from nuuops_sim.protocol import (
    ArnetCredentials,
    ArnetPacket,
    ArnetPacketStream,
    ArnetPayloadReader,
    ArnetPayloadWriter,
    ArnetSettings,
    arnet_commands,
)

REPO = Path(__file__).resolve().parents[2]
LOOPBACK_HOST = "127.0.0.1"
USERNAME = "sim-user"
PASSWORD = "sim-secret"  # noqa: S105 (test value)
STEP_COUNT = 3
SCAN_INTERVAL_MS = 100
WAIT_STEP_S = 0.01
WAIT_LIMIT_S = 60
POINT_BYTE_COUNT = 8
COUNT_BYTE_COUNT = 4
MAX_LASER_1_POINT_COUNT = 541
LOC_STATE_INITIALIZED = 0
# The box of scan-goal-occupied.yaml: 300 mm square at (6000, -300). The robot comes from
# the south, so Laser_1 sees the south face.
BOX_SOUTH_FACE_Y_MM = -450.0
BOX_WEST_X_MM, BOX_EAST_X_MM = 5850.0, 6150.0
# Three times the 10 mm range noise of the profile, plus the rounding to whole mm.
NEAR_FACE_MM = 35.0
MIN_POINTS_ON_FACE = 10
GOAL_OCCUPIED_TICK_COUNT = 100
FREEZE_HOLD_S = 0.3
FROZEN_TICK_COUNT = 3


@pytest.fixture
def root_dir(tmp_path: Path) -> Path:
    (tmp_path / "profiles").symlink_to(REPO / "profiles")
    (tmp_path / "maps").symlink_to(REPO / "maps")
    return tmp_path


def _options(root_dir: Path, scenario: str = "goto-arrive") -> SimOptions:
    return SimOptions(
        scenario_path=REPO / "scenarios" / f"{scenario}.yaml",
        root_dir=root_dir,
        mode=RunMode.FREE_RUN,
        arcl_host=LOOPBACK_HOST,
        arcl_port=0,
        arcl_password="secret",  # noqa: S106
        run_log_path=root_dir / "run.jsonl",
        arnet_settings=ArnetSettings(LOOPBACK_HOST, 0, ArnetCredentials(USERNAME, PASSWORD)),
        control_port=0,
        is_paused_at_start=True,
    )


async def _wait_for_ports(app: SimApplication, task: asyncio.Task[object]) -> tuple[int, int]:
    async with asyncio.timeout(WAIT_LIMIT_S):
        while not task.done():
            control_port, arnet_port = app.control_bound_port, app.arnet_bound_port
            if control_port is not None and arnet_port is not None:
                return control_port, arnet_port
            await asyncio.sleep(WAIT_STEP_S)
    pytest.fail("sim ended before its servers came up")


async def _read(stream: ArnetPacketStream) -> ArnetPacket:
    packet = await asyncio.wait_for(stream.read_packet(), WAIT_LIMIT_S)
    assert packet is not None, "the sim closed the connection"
    return packet


async def _log_in(stream: ArnetPacketStream) -> dict[str, int]:
    """Logs in as the scan client does. Returns the request numbers by name."""
    reader = ArnetPayloadReader((await _read(stream)).payload)
    reader.text()
    reader.u16()
    reader.u32()
    reader.u32()
    salt = reader.text()

    writer = ArnetPayloadWriter()
    writer.u16(0)
    writer.text(USERNAME)
    writer.raw(hashlib.md5(f"{salt}{PASSWORD}".encode(), usedforsecurity=False).digest())
    writer.text("6MTX")
    writer.u8(0)
    stream.send(ArnetPacket(arnet_commands.CLIENT_INTRODUCTION, writer.to_bytes()))
    stream.send(ArnetPacket(arnet_commands.CLIENT_TCP_ONLY))

    assert (await _read(stream)).command == arnet_commands.SERVER_CONNECTED
    names = ArnetPayloadReader((await _read(stream)).payload)
    numbers_by_name = {}
    for _ in range(names.u16()):
        number = names.u16()
        numbers_by_name[names.text()] = number
        names.text()
    for _ in range(3):
        await _read(stream)
    return numbers_by_name


async def _ask_once(stream: ArnetPacketStream, command: int) -> bytes:
    stream.send(ArnetPacket(command))
    reply = await _read(stream)
    assert reply.command == command
    return reply.payload


def _tick_poses(run_log: Path) -> list[dict[str, float]]:
    records = [json.loads(line) for line in run_log.read_text().splitlines()]
    return [record["payload"] for record in records if record["type"] == "tick"]


def _point_count(scan_payload: bytes) -> int:
    count = ArnetPayloadReader(scan_payload).u32()
    # The scan client refuses a payload that is not exactly this long.
    assert len(scan_payload) == COUNT_BYTE_COUNT + POINT_BYTE_COUNT * count
    return count


def test_client_logs_in_and_reads_one_new_scan_for_each_stepped_tick(root_dir: Path) -> None:
    async def main() -> None:
        app = SimApplication(_options(root_dir))
        task = asyncio.create_task(app.run())
        control_port, arnet_port = await _wait_for_ports(app, task)
        reader, writer = await asyncio.open_connection(LOOPBACK_HOST, arnet_port)
        stream = ArnetPacketStream(reader, writer)

        numbers_by_name = await _log_in(stream)
        laser_1_current = numbers_by_name["Laser_1Current"]
        first_scan = await _ask_once(stream, laser_1_current)

        subscribe = ArnetPayloadWriter()
        subscribe.u16(laser_1_current)
        subscribe.i32(SCAN_INTERVAL_MS)
        stream.send(ArnetPacket(arnet_commands.CLIENT_REQUEST, subscribe.to_bytes()))
        # One session handles its packets in order, so this reply proves the request is in.
        await _ask_once(stream, numbers_by_name["updateNumbers"])

        scans = []
        for _ in range(STEP_COUNT):
            await request(control_port, "POST", "/step")
            scans.append((await _read(stream)).payload)
        # After the steps: the score of the first snapshot comes from a scan with no points.
        loc_state = await _ask_once(stream, numbers_by_name["getLocState"])
        numbers = ArnetPayloadReader(await _ask_once(stream, numbers_by_name["updateNumbers"]))

        await request(control_port, "POST", "/stop")
        await asyncio.wait_for(task, WAIT_LIMIT_S)
        await stream.close()

        assert set(numbers_by_name) == {
            "getLocState",
            "updateNumbers",
            "Laser_1Current",
            "Laser_2Current",
        }
        # Asked before tick 1: the reply is a valid scan. It has no points, because the
        # engine measures the first ranges in its first step.
        assert _point_count(first_scan) <= MAX_LASER_1_POINT_COUNT
        assert loc_state[0] == LOC_STATE_INITIALIZED
        assert all(0 < _point_count(scan) <= MAX_LASER_1_POINT_COUNT for scan in scans)
        # Laser noise makes each scan new, so the changed-only filter of the scan client
        # passes one scan for each tick.
        assert len(set(scans)) == STEP_COUNT
        # The pose in updateNumbers is the pose of the last tick in the run log.
        numbers.i16()
        last_tick = _tick_poses(root_dir / "run.jsonl")[-1]
        assert (numbers.i32(), numbers.i32()) == (
            round(last_tick["x_mm"]),
            round(last_tick["y_mm"]),
        )
        # Control for the box test below: with no box, no point lies where its face is.
        assert not [point for point in _points_mm(scans[-1]) if _is_near_box_face(point)]

    asyncio.run(main())


def _points_mm(scan_payload: bytes) -> list[tuple[int, int]]:
    reader = ArnetPayloadReader(scan_payload)
    return [(reader.i32(), reader.i32()) for _ in range(reader.u32())]


def _is_near_box_face(point_mm: tuple[int, int]) -> bool:
    x_mm, y_mm = point_mm
    is_beside_face = BOX_WEST_X_MM <= x_mm <= BOX_EAST_X_MM
    return is_beside_face and abs(y_mm - BOX_SOUTH_FACE_Y_MM) <= NEAR_FACE_MM


def test_scan_shows_the_box_that_made_the_goto_fail(root_dir: Path) -> None:
    # The client must see in the scan what the robot saw: the goto fails with goal
    # occupied, and the map points of Laser_1 lie on the face of that box.
    async def main() -> None:
        app = SimApplication(_options(root_dir, "scan-goal-occupied"))
        task = asyncio.create_task(app.run())
        control_port, arnet_port = await _wait_for_ports(app, task)
        reader, writer = await asyncio.open_connection(LOOPBACK_HOST, arnet_port)
        stream = ArnetPacketStream(reader, writer)
        numbers_by_name = await _log_in(stream)

        for _ in range(GOAL_OCCUPIED_TICK_COUNT):
            await request(control_port, "POST", "/step")
        scan = await _ask_once(stream, numbers_by_name["Laser_1Current"])

        await request(control_port, "POST", "/stop")
        result = await asyncio.wait_for(task, WAIT_LIMIT_S)
        await stream.close()

        # Exit code 0: the scenario check saw the failure line of the goto.
        assert result.exit_code() == 0
        on_face = [point for point in _points_mm(scan) if _is_near_box_face(point)]
        assert len(on_face) >= MIN_POINTS_ON_FACE

    asyncio.run(main())


def test_busy_arnet_port_fails_the_start_and_closes_the_run_log(root_dir: Path) -> None:
    # A start that fails must not leave the ARCL port open or the run log unflushed.
    with socket.socket() as holder:
        holder.bind((LOOPBACK_HOST, 0))
        holder.listen()
        busy_port = holder.getsockname()[1]
        options = _options(root_dir)
        busy = ArnetSettings(LOOPBACK_HOST, busy_port, ArnetCredentials(USERNAME, PASSWORD))
        app = SimApplication(dataclasses.replace(options, arnet_settings=busy))

        with pytest.raises(OSError, match="in use"):
            asyncio.run(app.run())

    assert app.arnet_bound_port is None
    assert (root_dir / "run.jsonl").read_text().startswith('{"type":"header"')


def test_frozen_laser_sends_equal_scans_while_the_robot_pose_changes(root_dir: Path) -> None:
    # The fault a scan client must find from the data: each reply comes on time and the
    # pose is new, but the scan points do not change.
    async def main() -> None:
        app = SimApplication(_options(root_dir))
        task = asyncio.create_task(app.run())
        control_port, arnet_port = await _wait_for_ports(app, task)
        reader, writer = await asyncio.open_connection(LOOPBACK_HOST, arnet_port)
        stream = ArnetPacketStream(reader, writer)
        numbers_by_name = await _log_in(stream)
        update_numbers = numbers_by_name["updateNumbers"]

        subscribe = ArnetPayloadWriter()
        subscribe.u16(numbers_by_name["Laser_1Current"])
        subscribe.i32(SCAN_INTERVAL_MS)
        stream.send(ArnetPacket(arnet_commands.CLIENT_REQUEST, subscribe.to_bytes()))
        await _ask_once(stream, update_numbers)

        async def step() -> tuple[bytes, tuple[int, int]]:
            await request(control_port, "POST", "/step")
            scan = (await _read(stream)).payload
            numbers = ArnetPayloadReader(await _ask_once(stream, update_numbers))
            numbers.i16()
            return scan, (numbers.i32(), numbers.i32())

        # The goto of the scenario starts the drive. Two ticks give a scan from a moving robot.
        await step()
        last_scan, _ = await step()
        fault = {"type": "freeze_laser", "laser_name": "Laser_1", "hold_s": FREEZE_HOLD_S}
        reply = await request(control_port, "POST", "/faults", fault)
        frozen = [await step() for _ in range(FROZEN_TICK_COUNT)]
        scan_after_hold, _ = await step()

        await request(control_port, "POST", "/stop")
        await asyncio.wait_for(task, WAIT_LIMIT_S)
        await stream.close()

        assert reply.status < 300
        assert [scan for scan, _ in frozen] == [last_scan] * FROZEN_TICK_COUNT
        assert len({position_mm for _, position_mm in frozen}) == FROZEN_TICK_COUNT
        assert scan_after_hold != last_scan

    asyncio.run(main())
