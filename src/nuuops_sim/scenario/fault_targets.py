from dataclasses import dataclass

from nuuops_sim.port.arcl_fault_target import ArclFaultTarget
from nuuops_sim.port.arnet_fault_target import ArnetFaultTarget
from nuuops_sim.port.mqtt_fault_target import MqttFaultTarget
from nuuops_sim.port.navigation_fault_target import NavigationFaultTarget
from nuuops_sim.port.sensor_fault_target import SensorFaultTarget


@dataclass(frozen=True, slots=True)
class FaultTargets:
    """What the scenario faults act on.

    mqtt is None while MQTT is off (no --mqtt-url). arnet is None while ArNetworking is off
    (no --arnet-port).
    """

    arcl: ArclFaultTarget
    sensor: SensorFaultTarget
    navigation: NavigationFaultTarget
    mqtt: MqttFaultTarget | None = None
    arnet: ArnetFaultTarget | None = None
