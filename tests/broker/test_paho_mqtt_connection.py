"""Round trip through a real Mosquitto. Run with the compose broker up:

    NUUOPS_SIM_MQTT_TEST_URL=mqtts://127.0.0.1:8883 NUUOPS_SIM_MQTT_USERNAME=... \
    NUUOPS_SIM_MQTT_PASSWORD=... uv run pytest -m broker tests/broker --no-cov
"""

import os
import time
import uuid
from pathlib import Path

import pytest

from nuuops_sim.protocol.mqtt_message import MqttMessage
from nuuops_sim.protocol.mqtt_settings import MqttSettings
from nuuops_sim.protocol.paho_mqtt_connection import PahoMqttConnection

URL_ENV_NAME = "NUUOPS_SIM_MQTT_TEST_URL"
CA_FILE_ENV_NAME = "NUUOPS_SIM_MQTT_TEST_CA_FILE"
REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CA_FILE = REPO_ROOT / "docker" / "mqtt" / "secrets" / "ca.crt"
WAIT_S = 10.0
POLL_S = 0.05

pytestmark = [
    pytest.mark.broker,
    pytest.mark.skipif(URL_ENV_NAME not in os.environ, reason=f"set {URL_ENV_NAME} to run"),
]


def _wait_for(connection: PahoMqttConnection, expected: MqttMessage) -> list[MqttMessage]:
    received: list[MqttMessage] = []
    deadline = time.monotonic() + WAIT_S
    while expected not in received and time.monotonic() < deadline:
        # The first publishes go out before the TLS handshake ends and are dropped, so repeat.
        connection.publish(expected.topic, expected.payload)
        time.sleep(POLL_S)
        received.extend(connection.take_messages())
    return received


def test_connection_receives_what_it_publishes_over_tls() -> None:
    settings = MqttSettings.from_url(
        os.environ[URL_ENV_NAME],
        os.environ["NUUOPS_SIM_MQTT_USERNAME"],
        os.environ["NUUOPS_SIM_MQTT_PASSWORD"],
        Path(os.environ.get(CA_FILE_ENV_NAME, DEFAULT_CA_FILE)),
    )
    topic = f"nuuops-sim/test/{uuid.uuid4().hex}"
    expected = MqttMessage(topic, b'{"upd":1}')
    connection = PahoMqttConnection(settings, (topic,))

    connection.start()
    try:
        received = _wait_for(connection, expected)
    finally:
        connection.stop()

    assert expected in received
