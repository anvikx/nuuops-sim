import asyncio
import contextlib
import logging
from collections.abc import Callable
from datetime import datetime

from nuuops_sim.port.telemetry_port import TelemetryPort
from nuuops_sim.protocol.ngsi_ld_http_client import NgsiLdHttpClient
from nuuops_sim.protocol.ngsi_ld_request_error import NgsiLdRequestError
from nuuops_sim.protocol.sensor_entity_builder import JsonObject, SensorEntityBuilder

_LOG = logging.getLogger(__name__)
UPSERT_PATH = "/ngsi-ld/v1/entityOperations/upsert"
CREATE_PATH = "/ngsi-ld/v1/entities"
# 50 ticks of 0.1 s sum to 4.999999999999998, so a plain >= would slip a whole tick.
_TIME_EPSILON_S = 1e-9


class SensorEntityWriter:
    """Writes the sensor entities to Orion-LD once per period of virtual time.

    step() runs on the tick loop and only counts time and queues a payload, so the loop never
    waits on the network. A sender task drains the queue. The queue is bounded: when Orion-LD is
    slow the oldest payload is dropped (a stale reading is worth less than a fresh one) and
    counted. A failed request is logged and the next period tries again.

    observed_at uses wall time, not virtual time: NuuOps compares it with its own wall clock
    (30 s wait, 5 s skew), so a paused or free running sim must still stamp "now".
    """

    def __init__(
        self,
        telemetry: TelemetryPort,
        builder: SensorEntityBuilder,
        client: NgsiLdHttpClient,
        wall_clock: Callable[[], datetime],
        period_s: float = 5.0,
        queue_capacity: int = 4,
    ) -> None:
        if period_s <= 0 or queue_capacity < 1:
            msg = "period_s must be positive and queue_capacity at least 1"
            raise ValueError(msg)
        self._telemetry = telemetry
        self._builder = builder
        self._client = client
        self._wall_clock = wall_clock
        self._period_s = period_s
        self._queue: asyncio.Queue[list[JsonObject]] = asyncio.Queue(maxsize=queue_capacity)
        self._elapsed_s = 0.0
        self._is_robot_seeded = False
        self._sender: asyncio.Task[None] | None = None
        self.dropped_write_count = 0
        self.failed_write_count = 0

    def start(self) -> None:
        """Start the sender task. Call inside the running loop."""
        if self._sender is None:
            self._sender = asyncio.create_task(self._send_forever())

    async def stop(self) -> None:
        sender, self._sender = self._sender, None
        if sender is None:
            return
        sender.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await sender

    def step(self, dt_s: float) -> None:
        self._elapsed_s += dt_s
        if self._elapsed_s < self._period_s - _TIME_EPSILON_S:
            return

        # Drop every whole period at once: a long pause must not release a burst of writes.
        whole_periods = (self._elapsed_s + _TIME_EPSILON_S) // self._period_s
        self._elapsed_s = max(0.0, self._elapsed_s - whole_periods * self._period_s)
        snapshot = self._telemetry.snapshot()
        if snapshot.is_environment_write_stopped:
            return

        self._enqueue(self._builder.sensor_entities(snapshot, self._wall_clock()))

    def _enqueue(self, entities: list[JsonObject]) -> None:
        if self._queue.full():
            self._queue.get_nowait()
            self.dropped_write_count += 1
        self._queue.put_nowait(entities)

    async def _send_forever(self) -> None:
        while True:
            entities = await self._queue.get()
            await self._send_once(entities)

    async def _send_once(self, entities: list[JsonObject]) -> None:
        try:
            if not self._is_robot_seeded:
                await self._seed_robot()
            await self._client.post_json(UPSERT_PATH, entities)
        except NgsiLdRequestError as error:
            self.failed_write_count += 1
            _LOG.warning("Orion-LD write failed, retry next period: %s", error)

    async def _seed_robot(self) -> None:
        seed = self._builder.robot_seed(self._wall_clock())
        await self._client.post_json(CREATE_PATH, seed, is_conflict_ok=True)
        self._is_robot_seeded = True
