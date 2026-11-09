import asyncio
import json
import logging
from datetime import UTC, datetime

import pytest
from fake_orion_server import (
    HANG_FOREVER,
    FakeOrionServer,
    in_event_loop,
    running_fake_orion,
)
from sensor_telemetry_factory import telemetry_with

from nuuops_sim.model.environment_reading import EnvironmentReading
from nuuops_sim.model.robot_telemetry import RobotTelemetry
from nuuops_sim.port.telemetry_port import TelemetryPort
from nuuops_sim.protocol.fiware_connection import FiwareConnection
from nuuops_sim.protocol.fiware_entity_ids import FiwareEntityIds
from nuuops_sim.protocol.ngsi_ld_http_client import NgsiLdHttpClient
from nuuops_sim.protocol.ngsi_ld_request_error import NgsiLdRequestError
from nuuops_sim.protocol.sensor_entity_builder import SensorEntityBuilder
from nuuops_sim.protocol.sensor_entity_writer import SensorEntityWriter

PERIOD_S = 5.0
TICK_S = 0.1
TICKS_PER_PERIOD = 50
SHORT_TIMEOUT_S = 0.2
WAIT_S = 3.0
FIXED_NOW = datetime(2026, 11, 9, 10, 0, 0, tzinfo=UTC)
ENVIRONMENT = EnvironmentReading(600.0, 21.0, 40.0, 100.0, 45.0)


class FixedTelemetry(TelemetryPort):
    def __init__(self, telemetry: RobotTelemetry) -> None:
        self.telemetry = telemetry

    def snapshot(self) -> RobotTelemetry:
        return self.telemetry


def connection_to(fake: FakeOrionServer) -> FiwareConnection:
    return FiwareConnection(
        base_url=f"http://127.0.0.1:{fake.port}",
        connect_timeout_s=SHORT_TIMEOUT_S,
        read_timeout_s=SHORT_TIMEOUT_S,
    )


def make_writer(
    fake: FakeOrionServer,
    telemetry: TelemetryPort,
    queue_capacity: int = 4,
) -> SensorEntityWriter:
    return SensorEntityWriter(
        telemetry=telemetry,
        builder=SensorEntityBuilder(FiwareEntityIds()),
        client=NgsiLdHttpClient(connection_to(fake)),
        wall_clock=lambda: FIXED_NOW,
        period_s=PERIOD_S,
        queue_capacity=queue_capacity,
    )


def run_period(writer: SensorEntityWriter) -> None:
    for _ in range(TICKS_PER_PERIOD):
        writer.step(TICK_S)


async def wait_for(condition: object) -> None:
    async with asyncio.timeout(WAIT_S):
        while not condition():  # type: ignore[operator]
            await asyncio.sleep(0.01)


@in_event_loop
async def test_client_sends_tenant_context_and_json() -> None:
    async with running_fake_orion([204]) as fake:
        client = NgsiLdHttpClient(connection_to(fake))

        status = await client.post_json("/ngsi-ld/v1/entityOperations/upsert", [{"id": "x"}])

    request = fake.requests[0]
    assert status == 204
    assert request.request_line == "POST /ngsi-ld/v1/entityOperations/upsert HTTP/1.1"
    assert request.headers["fiware-service"] == "openiot"
    assert request.headers["fiware-servicepath"] == "/"
    assert "<http://context/ngsi-context.jsonld>" in request.headers["Link"]
    assert json.loads(request.body) == [{"id": "x"}]


@in_event_loop
async def test_client_raises_on_server_error() -> None:
    async with running_fake_orion([503]) as fake:
        with pytest.raises(NgsiLdRequestError, match="503"):
            await NgsiLdHttpClient(connection_to(fake)).post_json("/p", {})


@in_event_loop
async def test_client_accepts_conflict_only_when_asked() -> None:
    async with running_fake_orion([409, 409]) as fake:
        client = NgsiLdHttpClient(connection_to(fake))

        assert await client.post_json("/p", {}, is_conflict_ok=True) == 409
        with pytest.raises(NgsiLdRequestError):
            await client.post_json("/p", {})


@in_event_loop
async def test_client_times_out_instead_of_waiting_forever() -> None:
    # A hung Orion-LD must cost one read timeout, not a stuck sender.
    async with running_fake_orion([HANG_FOREVER]) as fake:
        with pytest.raises(NgsiLdRequestError):
            await NgsiLdHttpClient(connection_to(fake)).post_json("/p", {})


@in_event_loop
async def test_client_raises_when_nothing_listens() -> None:
    async with running_fake_orion([204]) as fake:
        client = NgsiLdHttpClient(connection_to(fake))
    with pytest.raises(NgsiLdRequestError, match="connect"):
        await client.post_json("/p", {})


@in_event_loop
async def test_writer_sends_one_upsert_per_period_after_seeding() -> None:
    async with running_fake_orion([201, 204]) as fake:
        writer = make_writer(fake, FixedTelemetry(telemetry_with(ENVIRONMENT)))
        writer.start()
        try:
            run_period(writer)
            await wait_for(lambda: len(fake.requests) == 2)
        finally:
            await writer.stop()

    seed, upsert = fake.requests
    assert seed.request_line.startswith("POST /ngsi-ld/v1/entities ")
    assert upsert.request_line.startswith("POST /ngsi-ld/v1/entityOperations/upsert ")
    assert [entity["id"] for entity in json.loads(upsert.body)] == [
        "urn:ngsi-ld:AirQualitySensor:GMW87:001",
        "urn:ngsi-ld:AirQualitySensor:SEN5X_SCD41:001",
        "urn:ngsi-ld:Microphone:SP22:001",
    ]


@in_event_loop
async def test_writer_waits_for_the_full_period() -> None:
    async with running_fake_orion([204]) as fake:
        writer = make_writer(fake, FixedTelemetry(telemetry_with(ENVIRONMENT)))
        writer.start()
        try:
            for _ in range(TICKS_PER_PERIOD - 1):
                writer.step(TICK_S)
            await asyncio.sleep(0.1)
        finally:
            await writer.stop()

    assert fake.requests == []


@in_event_loop
async def test_stopped_environment_writes_nothing() -> None:
    # The scenario fault "stop writes" must leave Orion-LD data stale for NuuOps to notice.
    stopped = telemetry_with(ENVIRONMENT, is_write_stopped=True)
    async with running_fake_orion([204]) as fake:
        writer = make_writer(fake, FixedTelemetry(stopped))
        writer.start()
        try:
            run_period(writer)
            await asyncio.sleep(0.1)
        finally:
            await writer.stop()

    assert fake.requests == []


@in_event_loop
async def test_full_queue_drops_the_oldest_and_counts() -> None:
    async with running_fake_orion([204]) as fake:
        writer = make_writer(fake, FixedTelemetry(telemetry_with(ENVIRONMENT)), queue_capacity=2)

        for _ in range(4):
            run_period(writer)

    assert writer.dropped_write_count == 2


@in_event_loop
async def test_failed_write_is_logged_and_next_period_retries(
    caplog: pytest.LogCaptureFixture,
) -> None:
    # Seed ok, first upsert 503, second upsert ok: the sim must survive and recover.
    async with running_fake_orion([201, 503, 204]) as fake:
        writer = make_writer(fake, FixedTelemetry(telemetry_with(ENVIRONMENT)))
        writer.start()
        try:
            with caplog.at_level(logging.WARNING):
                run_period(writer)
                await wait_for(lambda: writer.failed_write_count == 1)
                run_period(writer)
                await wait_for(lambda: len(fake.requests) == 3)
        finally:
            await writer.stop()

    assert "retry next period" in caplog.text


@in_event_loop
async def test_seed_is_retried_until_it_succeeds() -> None:
    async with running_fake_orion([500, 201, 204]) as fake:
        writer = make_writer(fake, FixedTelemetry(telemetry_with(ENVIRONMENT)))
        writer.start()
        try:
            run_period(writer)
            await wait_for(lambda: writer.failed_write_count == 1)
            run_period(writer)
            await wait_for(lambda: len(fake.requests) == 3)
        finally:
            await writer.stop()

    assert fake.requests[1].request_line.startswith("POST /ngsi-ld/v1/entities ")


def test_writer_rejects_a_zero_period() -> None:
    with pytest.raises(ValueError, match="period_s"):
        SensorEntityWriter(
            FixedTelemetry(telemetry_with(ENVIRONMENT)),
            SensorEntityBuilder(FiwareEntityIds()),
            NgsiLdHttpClient(FiwareConnection()),
            lambda: FIXED_NOW,
            period_s=0.0,
        )
