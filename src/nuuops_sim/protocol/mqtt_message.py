from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class MqttMessage:
    """One message received on a subscribed topic."""

    topic: str
    payload: bytes
