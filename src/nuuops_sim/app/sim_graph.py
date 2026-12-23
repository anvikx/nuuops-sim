from dataclasses import dataclass

from nuuops_sim.api.control_api import ControlApi
from nuuops_sim.log.run_log_writer import RunLogWriter
from nuuops_sim.protocol.arcl_server import ArclServer
from nuuops_sim.protocol.arnet_server import ArnetServer
from nuuops_sim.protocol.mqtt_telemetry_publisher import MqttTelemetryPublisher
from nuuops_sim.protocol.sensor_entity_writer import SensorEntityWriter
from nuuops_sim.runtime.after_sensor_stepper import AfterSensorStepper
from nuuops_sim.runtime.sim_runtime import SimRuntime
from nuuops_sim.scenario.scenario_runner import ScenarioRunner
from nuuops_sim.service.robot_sensors import RobotSensors


@dataclass(frozen=True, slots=True)
class SimGraph:
    """The built objects SimApplication needs after construction: to start, run and stop."""

    runtime: SimRuntime
    server: ArclServer
    scenario_runner: ScenarioRunner
    run_log: RunLogWriter
    sensors: RobotSensors
    telemetry_source: AfterSensorStepper
    entity_writer: SensorEntityWriter | None
    mqtt_publisher: MqttTelemetryPublisher | None
    control_api: ControlApi | None
    arnet_server: ArnetServer | None
