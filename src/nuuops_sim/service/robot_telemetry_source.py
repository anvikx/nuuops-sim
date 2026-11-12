from nuuops_sim.model import EnvironmentReading, RobotTelemetry
from nuuops_sim.port import BodyPort, SensorPort, TelemetryPort
from nuuops_sim.service.battery_model import BatteryModel
from nuuops_sim.service.docking_controller import DockingController
from nuuops_sim.service.environment_model import EnvironmentModel
from nuuops_sim.service.navigation_controller import NavigationController
from nuuops_sim.service.robot_temperature_model import RobotTemperatureModel


class RobotTelemetrySource(TelemetryPort):
    """Builds RobotTelemetry from the robot parts, and steps the battery and the environment.

    step() is the only owner of the battery step and of the EnvironmentModel timers and noise
    draw. snapshot() serves the cached tick reading and draws nothing: ARCL status commands
    call it at client pace, and a draw there would tie the random stream to client traffic.
    Call step() once after the sensor prime, as step(0.0), before the first snapshot().
    """

    # Six robot parts, and the temperature model that is None when the profile has no value.
    def __init__(  # noqa: PLR0913
        self,
        navigation: NavigationController,
        body: BodyPort,
        sensors: SensorPort,
        battery: BatteryModel,
        docking: DockingController,
        environment: EnvironmentModel,
        *,
        temperature: RobotTemperatureModel | None,
    ) -> None:
        self._navigation = navigation
        self._body = body
        self._sensors = sensors
        self._battery = battery
        self._docking = docking
        self._environment = environment
        self._temperature = temperature
        self._previous_distance_mm = body.odometry().distance_mm
        self._reading: EnvironmentReading | None = None

    def step(self, dt_s: float) -> None:
        """Tick step after the sensors: battery and temperature from the drive, then environment."""
        odometry = self._body.odometry()
        self._battery.step(dt_s, odometry.distance_mm - self._previous_distance_mm)
        self._previous_distance_mm = odometry.distance_mm
        if self._temperature is not None:
            self._temperature.step(dt_s, odometry.twist.linear_mm_s)
        self._environment.step(dt_s)
        # The localization pose is in map frame. Odometry pose starts at the origin instead.
        self._reading = self._environment.read(self._sensors.localization().pose)

    def snapshot(self) -> RobotTelemetry:
        if self._reading is None:
            msg = "snapshot() before the first step()"
            raise RuntimeError(msg)

        localization = self._sensors.localization()
        return RobotTelemetry(
            pose=localization.pose,
            velocity=self._body.odometry().twist,
            localization_score=localization.score,
            state_of_charge_percent=self._battery.state_of_charge_percent,
            temperature_deg_c=(
                None if self._temperature is None else self._temperature.temperature_deg_c
            ),
            docking_state=self._docking.docking_state,
            forced_docking_state=self._docking.forced_docking_state,
            charge_state=self._docking.charge_state,
            e_stop_state=self._navigation.e_stop_state,
            activity=self._navigation.activity,
            activity_target_name=self._navigation.activity_target_name,
            active_fault_names=(
                *self._navigation.active_fault_names(),
                *self._sensors.active_fault_names(),
            ),
            environment=self._reading,
            is_environment_write_stopped=self._environment.is_write_stopped,
        )
