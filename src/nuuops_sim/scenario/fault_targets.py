from dataclasses import dataclass

from nuuops_sim.port.link_fault_target import LinkFaultTarget
from nuuops_sim.port.mqtt_fault_target import MqttFaultTarget
from nuuops_sim.port.navigation_fault_target import NavigationFaultTarget
from nuuops_sim.port.sensor_fault_target import SensorFaultTarget


@dataclass(frozen=True, slots=True)
class FaultTargets:
    """What the scenario faults act on. mqtt is None while MQTT is off (no --mqtt-url)."""

    link: LinkFaultTarget
    sensor: SensorFaultTarget
    navigation: NavigationFaultTarget
    mqtt: MqttFaultTarget | None = None
