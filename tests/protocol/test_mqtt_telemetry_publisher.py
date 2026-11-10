import json
import logging
from dataclasses import replace
from datetime import UTC, datetime

import pytest
from fake_mqtt_connection import FakeMqttConnection
from sensor_telemetry_factory import telemetry_with

from nuuops_sim.model.environment_reading import EnvironmentReading
from nuuops_sim.model.pose import Pose
from nuuops_sim.model.robot_telemetry import RobotTelemetry
from nuuops_sim.model.twist import Twist
from nuuops_sim.port.telemetry_port import TelemetryPort
from nuuops_sim.protocol.arcl_line_formatter import ArclLineFormatter
from nuuops_sim.protocol.mqtt_device_clock import MqttDeviceClock
from nuuops_sim.protocol.mqtt_message import MqttMessage
from nuuops_sim.protocol.mqtt_payload_builder import MqttPayloadBuilder
from nuuops_sim.protocol.mqtt_telemetry_publisher import MqttTelemetryPublisher
from nuuops_sim.protocol.mqtt_topics import (
    LOCALIZATION_SCORE_REQUEST_TOPIC,
    LOCALIZATION_SCORE_TOPIC,
    POSE_TOPIC,
    STATUS_TOPIC,
)

TICK_S = 0.1
WALL_NOW = datetime(2026, 11, 9, 10, 0, 0, tzinfo=UTC)
WALL_NOW_MS = int(WALL_NOW.timestamp() * 1000)
NO_TEMPERATURE = -127
ENVIRONMENT = EnvironmentReading(600.0, 21.0, 40.0, 100.0, 45.0)
IDLE = telemetry_with(ENVIRONMENT)
MOVING = replace(IDLE, velocity=Twist(400.0, 0.0))
SCORE_EVERY_SECOND = MqttMessage(LOCALIZATION_SCORE_REQUEST_TOPIC, b'{"interval":"1s"}')


class SwitchableTelemetry(TelemetryPort):
    def __init__(self, telemetry: RobotTelemetry) -> None:
        self.telemetry = telemetry

    def snapshot(self) -> RobotTelemetry:
        return self.telemetry


class PublisherRig:
    def __init__(self, telemetry: RobotTelemetry = IDLE) -> None:
        self.telemetry = SwitchableTelemetry(telemetry)
        self.connection = FakeMqttConnection()
        self.publisher = MqttTelemetryPublisher(
            self.telemetry,
            self.connection,
            MqttPayloadBuilder(ArclLineFormatter()),
            MqttDeviceClock(lambda: WALL_NOW),
        )

    def run_ticks(self, tick_count: int) -> None:
        for _ in range(tick_count):
            self.publisher.step(TICK_S)

    def count_on(self, topic: str) -> int:
        return len(self.connection.payloads_on(topic))


def test_status_goes_out_every_assumed_period() -> None:
    rig = PublisherRig()

    rig.run_ticks(10)

    assert rig.count_on(STATUS_TOPIC) == 5


def test_status_payload_uses_the_arcl_wording() -> None:
    # Both channels describe the same robot, so NuuOps must not see two status texts.
    telemetry = replace(IDLE, state_of_charge_percent=81.26)
    rig = PublisherRig(telemetry)

    rig.run_ticks(2)

    assert rig.connection.payloads_on(STATUS_TOPIC) == [
        {
            "upd": WALL_NOW_MS,
            "status": ArclLineFormatter().status_text(telemetry),
            "state_of_charge": 81.3,
            "temperature": NO_TEMPERATURE,
        }
    ]


def test_idle_robot_sends_no_pose() -> None:
    rig = PublisherRig()

    rig.run_ticks(20)

    assert rig.count_on(POSE_TOPIC) == 0


def test_move_start_sends_a_pose_at_once_then_by_period() -> None:
    rig = PublisherRig(replace(MOVING, pose=Pose(1234.4, -56.6, 89.6)))

    rig.run_ticks(1)
    assert rig.connection.payloads_on(POSE_TOPIC) == [
        {"upd": WALL_NOW_MS, "x": 1234, "y": -57, "th": 90}
    ]

    rig.run_ticks(12)
    # 1.2 s of motion at 0.13 s is 9 periods, plus the pose at the start.
    assert rig.count_on(POSE_TOPIC) == 10


def test_stop_sends_the_rest_pose_once_then_no_more() -> None:
    # Without the rest pose NuuOps keeps the last moving pose, up to one period of travel short.
    rig = PublisherRig(MOVING)
    rig.run_ticks(5)
    sent_while_moving = rig.count_on(POSE_TOPIC)

    rig.telemetry.telemetry = replace(IDLE, pose=Pose(2000.0, 500.0, 45.0))
    rig.run_ticks(10)

    poses = rig.connection.payloads_on(POSE_TOPIC)
    assert len(poses) == sent_while_moving + 1
    assert (poses[-1]["x"], poses[-1]["y"], poses[-1]["th"]) == (2000, 500, 45)


def test_upd_rises_per_topic_when_the_wall_clock_stands_still() -> None:
    # Free run steps far faster than wall time, and NuuOps drops a repeated upd.
    rig = PublisherRig(MOVING)

    rig.run_ticks(20)

    for topic in (STATUS_TOPIC, POSE_TOPIC):
        stamps = [payload["upd"] for payload in rig.connection.payloads_on(topic)]
        assert stamps == sorted(set(stamps))


def test_no_score_until_a_client_asks() -> None:
    rig = PublisherRig()

    rig.run_ticks(30)

    assert rig.count_on(LOCALIZATION_SCORE_TOPIC) == 0


def test_score_goes_out_at_the_requested_interval_as_percent_text() -> None:
    rig = PublisherRig(replace(IDLE, localization_score=0.474))
    rig.connection.incoming.append(SCORE_EVERY_SECOND)

    rig.run_ticks(30)

    payloads = rig.connection.payloads_on(LOCALIZATION_SCORE_TOPIC)
    assert len(payloads) == 3
    assert payloads[0] == {"upd": WALL_NOW_MS, "value": "47"}


def test_last_score_request_sets_the_interval() -> None:
    rig = PublisherRig()
    half_second = MqttMessage(LOCALIZATION_SCORE_REQUEST_TOPIC, b'{"interval":"500ms"}')
    rig.connection.incoming.extend([SCORE_EVERY_SECOND, half_second])

    rig.run_ticks(10)

    assert rig.count_on(LOCALIZATION_SCORE_TOPIC) == 2


@pytest.mark.parametrize(
    "payload",
    [b"not json", b"[]", b'{"interval":1}', b'{"interval":"1min"}', b'{"interval":"0s"}'],
)
def test_bad_score_request_is_logged_and_ignored(
    payload: bytes, caplog: pytest.LogCaptureFixture
) -> None:
    rig = PublisherRig()
    rig.connection.incoming.append(MqttMessage(LOCALIZATION_SCORE_REQUEST_TOPIC, payload))

    with caplog.at_level(logging.WARNING):
        rig.run_ticks(20)

    assert rig.count_on(LOCALIZATION_SCORE_TOPIC) == 0
    assert "score request" in caplog.text


def test_message_on_another_topic_is_not_a_score_request() -> None:
    rig = PublisherRig()
    rig.connection.incoming.append(MqttMessage("itk/cmd/other", SCORE_EVERY_SECOND.payload))

    rig.run_ticks(20)

    assert rig.count_on(LOCALIZATION_SCORE_TOPIC) == 0


def test_stall_holds_every_topic_then_resumes_without_a_burst() -> None:
    # NuuOps marks the robot stale after 10 s without status. The stall lets a test reach that.
    rig = PublisherRig(MOVING)
    rig.connection.incoming.append(SCORE_EVERY_SECOND)
    rig.run_ticks(1)
    sent_before = len(rig.connection.published)

    rig.publisher.stall_telemetry(2.0)
    rig.run_ticks(20)
    assert len(rig.connection.published) == sent_before

    rig.run_ticks(2)
    assert rig.count_on(STATUS_TOPIC) == 1
    assert len(rig.connection.published) - sent_before <= 3


def test_stop_during_a_stall_sends_the_rest_pose_after_it() -> None:
    rig = PublisherRig(MOVING)
    rig.run_ticks(3)
    sent_while_moving = rig.count_on(POSE_TOPIC)

    rig.publisher.stall_telemetry(0.5)
    rig.telemetry.telemetry = replace(IDLE, pose=Pose(2000.0, 500.0, 45.0))
    rig.run_ticks(10)

    poses = rig.connection.payloads_on(POSE_TOPIC)
    assert len(poses) == sent_while_moving + 1
    assert (poses[-1]["x"], poses[-1]["y"], poses[-1]["th"]) == (2000, 500, 45)


def test_step_back_clock_sends_an_older_upd() -> None:
    # NuuOps must keep dropping these until the clock passes its last upd again.
    rig = PublisherRig()
    rig.run_ticks(2)

    rig.publisher.step_back_clock(5000)
    rig.run_ticks(2)

    stamps = [payload["upd"] for payload in rig.connection.payloads_on(STATUS_TOPIC)]
    assert stamps == [WALL_NOW_MS, WALL_NOW_MS - 5000]


@pytest.mark.parametrize("hold_s", [0.0, -1.0])
def test_stall_hold_must_be_positive(hold_s: float) -> None:
    with pytest.raises(ValueError, match="hold_s"):
        PublisherRig().publisher.stall_telemetry(hold_s)


def test_start_and_stop_drive_the_connection() -> None:
    rig = PublisherRig()

    rig.publisher.start()
    assert rig.connection.is_started

    rig.publisher.stop()
    assert not rig.connection.is_started


def test_payloads_are_compact_json() -> None:
    rig = PublisherRig(MOVING)

    rig.run_ticks(1)

    assert b" " not in rig.connection.published[0].payload
    assert json.loads(rig.connection.published[0].payload)["upd"] == WALL_NOW_MS
