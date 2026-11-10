from abc import ABC, abstractmethod


class MqttFaultTarget(ABC):
    """Faults on the MQTT telemetry connection. Only the scenario layer calls it."""

    @abstractmethod
    def stall_telemetry(self, hold_s: float) -> None:
        """Publish nothing for hold_s of virtual time, while the broker session stays up."""

    @abstractmethod
    def step_back_clock(self, step_ms: int) -> None:
        """Move the robot clock back by step_ms, as an NTP correction does."""
