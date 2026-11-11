import asyncio
import logging
from collections.abc import AsyncIterator, Awaitable, Callable
from contextlib import asynccontextmanager

import pytest
from fake_control_target import FakeControlTarget
from http_client import request, send_raw

from nuuops_sim.api import ControlApi, ControlLimits, ControlRouter
from nuuops_sim.config import DropNextLinesFault
from nuuops_sim.model import BoxPlacement, Pose, RectangleShape


@asynccontextmanager
async def _api(
    target: FakeControlTarget, limits: ControlLimits | None = None
) -> AsyncIterator[ControlApi]:
    api = ControlApi("127.0.0.1", 0, ControlRouter(target, target), limits)
    await api.start()
    try:
        yield api
    finally:
        await api.stop()


def _run(case: Callable[[FakeControlTarget, ControlApi], Awaitable[None]]) -> None:
    async def main() -> None:
        target = FakeControlTarget()
        async with _api(target) as api:
            await case(target, api)

    asyncio.run(main())


def _run_limited(limits: ControlLimits, case: Callable[[int], Awaitable[None]]) -> None:
    async def main() -> None:
        async with _api(FakeControlTarget(), limits) as api:
            await case(api.bound_port)

    asyncio.run(main())


def test_status_reports_run_state() -> None:
    async def case(_: FakeControlTarget, api: ControlApi) -> None:
        reply = await request(api.bound_port, "GET", "/status")

        assert reply.status == 200
        assert reply.body == {
            "scenario": "demo",
            "mode": "free_run",
            "state": "running",
            "tick_count": 7,
            "virtual_time_us": 700_000,
            "outcomes": [],
        }

    _run(case)


def test_pause_resume_stop_call_the_target() -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        paused = await request(api.bound_port, "POST", "/pause")
        resumed = await request(api.bound_port, "POST", "/resume")
        stopped = await request(api.bound_port, "POST", "/stop")

        assert paused.body["state"] == "paused"
        assert resumed.body["state"] == "running"
        assert stopped.status == 200
        assert target.calls == ["pause", "resume", "stop"]

    _run(case)


def test_step_runs_one_tick_only_while_paused() -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        refused = await request(api.bound_port, "POST", "/step")
        target.is_paused = True
        accepted = await request(api.bound_port, "POST", "/step")

        assert refused.status == 409
        assert accepted.status == 200
        assert target.calls == ["step"]

    _run(case)


def test_valid_fault_is_queued_not_applied() -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        reply = await request(
            api.bound_port, "POST", "/faults", {"type": "drop_next_lines", "count": 2}
        )

        assert reply.status == 202
        assert reply.body == {"queued": "drop_next_lines"}
        assert target.faults == [DropNextLinesFault(type="drop_next_lines", count=2)]

    _run(case)


@pytest.mark.parametrize(
    "document",
    [{"type": "nope"}, {"type": "drop_next_lines"}, {"type": "drop_connection", "extra": 1}, []],
)
def test_invalid_fault_gets_422_and_is_not_queued(document: object) -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        reply = await request(api.bound_port, "POST", "/faults", document)

        assert reply.status == 422
        assert reply.body["details"]
        assert target.faults == []

    _run(case)


def test_fault_body_that_is_not_json_gets_400() -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        raw = b"POST /faults HTTP/1.1\r\nContent-Length: 3\r\n\r\n{{{"
        reply = await send_raw(api.bound_port, raw)

        assert reply.status == 400
        assert target.faults == []

    _run(case)


BOX_BODY = {
    "type": "box",
    "id": "box-1",
    "pose": {"x_mm": 1000, "y_mm": 2000, "heading_deg": 90},
    "length_mm": 1200,
    "width_mm": 800,
}


def test_valid_obstacle_is_added_at_once() -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        reply = await request(api.bound_port, "POST", "/obstacles", BOX_BODY)

        assert reply.status == 201
        assert reply.body == {"added": "box-1", "type": "box"}
        assert target.obstacles == {
            "box-1": BoxPlacement("box-1", Pose(1000, 2000, 90), RectangleShape(1200, 800))
        }

    _run(case)


def test_obstacle_id_in_use_gets_409_and_keeps_the_first() -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        await request(api.bound_port, "POST", "/obstacles", BOX_BODY)
        moved = {**BOX_BODY, "pose": {"x_mm": 0, "y_mm": 0, "heading_deg": 0}}

        reply = await request(api.bound_port, "POST", "/obstacles", moved)

        assert reply.status == 409
        assert target.obstacles["box-1"].centre == Pose(1000, 2000, 90)

    _run(case)


@pytest.mark.parametrize(
    "document",
    [
        {**BOX_BODY, "type": "forklift"},
        {**BOX_BODY, "width_mm": 0},
        # json.loads reads Infinity, and an infinite size breaks the people walls.
        {**BOX_BODY, "length_mm": float("inf")},
        {**BOX_BODY, "pose": {"x_mm": float("inf"), "y_mm": 0, "heading_deg": 0}},
        {
            "type": "cart",
            "id": "cart-1",
            "path": [{"x_mm": 1, "y_mm": 1}, {"x_mm": 1, "y_mm": 1}],
            "speed_mm_s": 500,
            "length_mm": 1000,
            "width_mm": 500,
        },
        [],
    ],
)
def test_invalid_obstacle_gets_422_and_is_not_added(document: object) -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        reply = await request(api.bound_port, "POST", "/obstacles", document)

        assert reply.status == 422
        assert reply.body["error"] == "invalid obstacle"
        assert reply.body["details"]
        assert target.obstacles == {}

    _run(case)


def test_delete_removes_the_obstacle_then_gets_404() -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        await request(api.bound_port, "POST", "/obstacles", BOX_BODY)

        removed = await request(api.bound_port, "DELETE", "/obstacles?id=box-1")
        again = await request(api.bound_port, "DELETE", "/obstacles?id=box-1")

        assert (removed.status, removed.body) == (200, {"removed": "box-1"})
        assert again.status == 404
        assert target.obstacles == {}

    _run(case)


@pytest.mark.parametrize("query", ["", "?id=", "?id=a&id=b"])
def test_delete_without_exactly_one_id_gets_400(query: str) -> None:
    async def case(_: FakeControlTarget, api: ControlApi) -> None:
        reply = await request(api.bound_port, "DELETE", f"/obstacles{query}")

        assert reply.status == 400

    _run(case)


def test_log_passes_after_line_and_a_bounded_page_size() -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        reply = await request(api.bound_port, "GET", "/log?after_line=5")

        assert reply.body == {"records": [{"type": "tick"}], "next_after_line": 6}
        assert target.log_requests == [(5, 200)]

    _run(case)


@pytest.mark.parametrize("query", ["after_line=-1", "after_line=x", "after_line=1&after_line=2"])
def test_bad_after_line_gets_400(query: str) -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        reply = await request(api.bound_port, "GET", f"/log?{query}")

        assert reply.status == 400
        assert target.log_requests == []

    _run(case)


def test_unknown_path_gets_404() -> None:
    async def case(_: FakeControlTarget, api: ControlApi) -> None:
        assert (await request(api.bound_port, "GET", "/nope")).status == 404

    _run(case)


def test_wrong_method_gets_405_with_allow_header() -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        reply = await request(api.bound_port, "GET", "/pause")

        assert reply.status == 405
        assert reply.headers["Allow"] == "POST"
        assert target.calls == []

    _run(case)


@pytest.mark.parametrize(
    "raw",
    [
        b"garbage\r\n\r\n",
        b"GET /status FTP/1.0\r\n\r\n",
        b"GET /status HTTP/1.1\r\nno-colon\r\n\r\n",
        b"POST /faults HTTP/1.1\r\nContent-Length: abc\r\n\r\n",
        b"POST /faults HTTP/1.1\r\nTransfer-Encoding: chunked\r\n\r\n",
        b"POST /faults HTTP/1.1\r\nContent-Length: 10\r\n\r\nab",
    ],
)
def test_malformed_request_gets_400(raw: bytes) -> None:
    async def case(_: FakeControlTarget, api: ControlApi) -> None:
        reply = await send_raw(api.bound_port, raw + b"")

        assert reply.status == 400

    _run(case)


def test_handler_failure_gets_500_without_detail(caplog: pytest.LogCaptureFixture) -> None:
    async def case(target: FakeControlTarget, api: ControlApi) -> None:
        target.failure = RuntimeError("secret internal detail")
        reply = await request(api.bound_port, "GET", "/status")

        assert reply.status == 500
        assert reply.body == {"error": "internal error"}

    with caplog.at_level(logging.ERROR):
        _run(case)
    assert "secret internal detail" in caplog.text


def test_oversized_line_gets_431() -> None:
    async def case(port: int) -> None:
        reply = await send_raw(port, b"GET /" + b"a" * 500 + b" HTTP/1.1\r\n\r\n")

        assert reply.status == 431

    _run_limited(ControlLimits(max_line_bytes=100), case)


def test_too_many_headers_gets_431() -> None:
    async def case(port: int) -> None:
        headers = b"".join(b"H%d: v\r\n" % index for index in range(5))
        reply = await send_raw(port, b"GET /status HTTP/1.1\r\n" + headers + b"\r\n")

        assert reply.status == 431

    _run_limited(ControlLimits(max_header_count=3), case)


def test_oversized_body_gets_413() -> None:
    async def case(port: int) -> None:
        reply = await send_raw(port, b"POST /faults HTTP/1.1\r\nContent-Length: 999\r\n\r\n")

        assert reply.status == 413

    _run_limited(ControlLimits(max_body_bytes=100), case)


def test_slow_client_gets_408() -> None:
    async def case(port: int) -> None:
        reader, writer = await asyncio.open_connection("127.0.0.1", port)
        writer.write(b"GET /status HTTP/1.1\r\n")
        data = await asyncio.wait_for(reader.read(), timeout=3)
        writer.close()

        assert data.startswith(b"HTTP/1.1 408")

    _run_limited(ControlLimits(read_timeout_s=0.1), case)


def test_connections_over_the_limit_get_503() -> None:
    async def case(port: int) -> None:
        idle = [await asyncio.open_connection("127.0.0.1", port) for _ in range(2)]
        await asyncio.sleep(0.05)
        reply = await request(port, "GET", "/status")
        for _, writer in idle:
            writer.close()

        assert reply.status == 503

    _run_limited(ControlLimits(max_connections=2, read_timeout_s=2), case)


def test_stop_is_idempotent_and_frees_the_port() -> None:
    async def main() -> None:
        api = ControlApi("127.0.0.1", 0, ControlRouter(FakeControlTarget(), FakeControlTarget()))
        await api.start()
        port = api.bound_port
        await api.stop()
        await api.stop()

        with pytest.raises(ConnectionRefusedError):
            await asyncio.open_connection("127.0.0.1", port)

    asyncio.run(main())
