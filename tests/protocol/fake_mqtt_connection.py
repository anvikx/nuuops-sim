"""An in-memory MqttConnection, so the publisher tests need no broker."""

import json

from nuuops_sim.protocol.mqtt_connection import MqttConnection
from nuuops_sim.protocol.mqtt_message import MqttMessage


class FakeMqttConnection(MqttConnection):
    def __init__(self) -> None:
        self.published: list[MqttMessage] = []
        self.incoming: list[MqttMessage] = []
        self.is_started = False

    def start(self) -> None:
        self.is_started = True

    def stop(self) -> None:
        self.is_started = False

    def publish(self, topic: str, payload: bytes) -> None:
        self.published.append(MqttMessage(topic, payload))

    def take_messages(self) -> list[MqttMessage]:
        taken, self.incoming = self.incoming, []
        return taken

    def payloads_on(self, topic: str) -> list[dict[str, object]]:
        return [json.loads(message.payload) for message in self.published if message.topic == topic]
