from abc import ABC, abstractmethod

from nuuops_sim.protocol.mqtt_message import MqttMessage


class MqttConnection(ABC):
    """One broker session. No method waits on the network: the tick loop calls them."""

    @abstractmethod
    def start(self) -> None:
        """Connect in the background, and connect again after each loss."""

    @abstractmethod
    def stop(self) -> None:
        """Disconnect and end the background work."""

    @abstractmethod
    def publish(self, topic: str, payload: bytes) -> None:
        """Send at QoS 0, not retained. A message the connection cannot send is dropped."""

    @abstractmethod
    def take_messages(self) -> list[MqttMessage]:
        """Messages received on the subscribed topics since the last call, oldest first."""
