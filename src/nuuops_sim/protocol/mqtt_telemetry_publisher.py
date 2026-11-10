import logging
from collections.abc import Callable

from nuuops_sim.model.robot_telemetry import RobotTelemetry
from nuuops_sim.port.mqtt_fault_target import MqttFaultTarget
from nuuops_sim.port.telemetry_port import TelemetryPort
from nuuops_sim.protocol.mqtt_connection import MqttConnection
from nuuops_sim.protocol.mqtt_device_clock import MqttDeviceClock
from nuuops_sim.protocol.mqtt_payload_builder import MqttPayloadBuilder
from nuuops_sim.protocol.mqtt_topic_schedule import MqttTopicSchedule
from nuuops_sim.protocol.mqtt_topics import (
    LOCALIZATION_SCORE_REQUEST_TOPIC,
    LOCALIZATION_SCORE_TOPIC,
    POSE_TOPIC,
    STATUS_TOPIC,
)
from nuuops_sim.protocol.period_timer import PeriodTimer
from nuuops_sim.protocol.score_request_parser import ScoreRequestParser

_LOG = logging.getLogger(__name__)
_MAX_LOGGED_PAYLOAD_BYTES = 80

type PayloadFactory = Callable[[RobotTelemetry, int], bytes]


class MqttTelemetryPublisher(MqttFaultTarget):
    """Publishes the telemetry topics that MqttTopicSchedule says are due, and holds them back
    during a stall.

    step() runs on the tick loop. It only builds payloads and hands them to the connection, which
    sends them from its own thread, so the loop never waits on the broker. Publishing reads
    the snapshot and changes no sim state, so runs stay repeatable with or without MQTT.
    """

    def __init__(
        self,
        telemetry: TelemetryPort,
        connection: MqttConnection,
        payloads: MqttPayloadBuilder,
        device_clock: MqttDeviceClock,
    ) -> None:
        self._telemetry = telemetry
        self._connection = connection
        self._payloads = payloads
        self._device_clock = device_clock
        self._schedule = MqttTopicSchedule()
        self._score_requests = ScoreRequestParser()
        self._stall_timer: PeriodTimer | None = None
        self._payload_factories: dict[str, PayloadFactory] = {
            STATUS_TOPIC: payloads.status,
            POSE_TOPIC: payloads.pose,
            LOCALIZATION_SCORE_TOPIC: payloads.localization_score,
        }

    def start(self) -> None:
        self._connection.start()

    def stop(self) -> None:
        self._connection.stop()

    def stall_telemetry(self, hold_s: float) -> None:
        if hold_s <= 0:
            msg = f"hold_s must be positive, got {hold_s}"
            raise ValueError(msg)
        self._stall_timer = PeriodTimer(hold_s)

    def step_back_clock(self, step_ms: int) -> None:
        self._device_clock.step_back(step_ms)

    def step(self, dt_s: float) -> None:
        self._take_score_requests()

        # The schedule stands still through a stall. A move that starts or ends during the stall
        # then still sends its pose on the first tick after it.
        if self._stall_timer is not None:
            if self._stall_timer.advance(dt_s):
                self._stall_timer = None
            return

        snapshot = self._telemetry.snapshot()
        for topic in self._schedule.advance(dt_s, snapshot.velocity):
            upd_ms = self._device_clock.stamp_ms(topic)
            self._connection.publish(topic, self._payload_factories[topic](snapshot, upd_ms))

    def _take_score_requests(self) -> None:
        for message in self._connection.take_messages():
            if message.topic != LOCALIZATION_SCORE_REQUEST_TOPIC:
                continue
            period_s = self._score_requests.period_s(message.payload)
            if period_s is None:
                _LOG.warning(
                    "Ignored a score request with no valid interval: %r",
                    message.payload[:_MAX_LOGGED_PAYLOAD_BYTES],
                )
                continue
            self._schedule.request_score(period_s)
