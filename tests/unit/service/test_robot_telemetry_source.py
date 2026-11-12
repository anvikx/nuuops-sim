from dataclasses import replace

import pytest
from corridor_scene import START, corridor_segments_mm, corridor_world, scan_segments
from engine_sensor_port import EngineSensorPort
from kinematic_sim_engine import KinematicSimEngine
from navigation_rig import NavigationRig
from sensing_helpers import make_laser

from nuuops_sim.model import (
    ChargeState,
    Dock,
    DockingState,
    EStopState,
    ForcedDockingState,
    Pose,
    RobotActivity,
    RobotBodySpec,
)
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import (
    BatteryModel,
    DockingController,
    EnvironmentModel,
    RobotTelemetrySource,
    RobotTemperatureModel,
)

LASER = make_laser()
SPEC = RobotBodySpec(
    696.0, 500.0, 500.0, 210.0, 140.0, 250.0, 270.0, 300.0, 150.0, 1300.0, (LASER,)
)
DOCK = Dock("Dock1", Pose(4000.0, 0.0, 0.0))


# The value Nuusku sent in its ARCL status on 2026-11-12.
IDLE_TEMPERATURE_DEG_C = 34.0


class Setup:
    def __init__(
        self, seed: int = 1, idle_temperature_deg_c: float | None = IDLE_TEMPERATURE_DEG_C
    ) -> None:
        segments_mm = corridor_segments_mm()
        engine = KinematicSimEngine(START)
        sensors = EngineSensorPort(
            engine, lambda _name, pose: scan_segments(pose, LASER, segments_mm)
        )
        world = replace(corridor_world(), docks=(DOCK,))
        self.sensors = sensors
        self.rig = NavigationRig(world, engine, SPEC, sensors, after_engine=self._after_engine)
        self.battery = BatteryModel(20.0, initial_percent=50.0)
        self.docking = DockingController(
            self.rig.controller, (DOCK,), self.battery, lambda: self.rig.stamp_us
        )
        self.environment = EnvironmentModel(SeedSource(seed).random_for("environment"))
        self.temperature = (
            None
            if idle_temperature_deg_c is None
            else RobotTemperatureModel(
                idle_temperature_deg_c, 8.0, 600.0, SPEC.max_linear_velocity_mm_s
            )
        )
        self.source = RobotTelemetrySource(
            self.rig.controller,
            self.rig.body,
            sensors,
            self.battery,
            self.docking,
            self.environment,
            temperature=self.temperature,
        )
        self.source.step(0.0)

    def _after_engine(self, dt_s: float, _stamp_us: int) -> None:
        self.docking.step(dt_s)
        self.source.step(dt_s)


def test_snapshot_fields_come_from_their_sources() -> None:
    setup = Setup()
    setup.rig.controller.go_to_goal("Near")
    setup.rig.run_for(1.0)

    snapshot = setup.source.snapshot()

    assert snapshot.activity is RobotActivity.GOING_TO_GOAL
    assert snapshot.activity_target_name == "Near"
    assert snapshot.pose == setup.rig.engine.true_pose()
    assert snapshot.velocity == setup.rig.body.odometry().twist
    assert snapshot.velocity.linear_mm_s > 0.0
    assert snapshot.localization_score == 1.0
    assert snapshot.state_of_charge_percent == setup.battery.state_of_charge_percent
    assert snapshot.state_of_charge_percent < 50.0
    assert snapshot.e_stop_state is EStopState.RELEASED
    assert snapshot.docking_state is DockingState.UNDOCKED
    assert snapshot.forced_docking_state is ForcedDockingState.UNFORCED
    assert snapshot.charge_state is ChargeState.NOT_CHARGING
    assert setup.temperature is not None
    assert snapshot.temperature_deg_c == setup.temperature.temperature_deg_c
    assert snapshot.is_environment_write_stopped is False


def test_unknown_temperature_gives_no_reading() -> None:
    # ARCL then sends -127, as a robot without a temperature sensor does.
    assert Setup(idle_temperature_deg_c=None).source.snapshot().temperature_deg_c is None


def test_driving_warms_the_robot_and_parking_does_not() -> None:
    parked = Setup()
    driving = Setup()
    driving.rig.controller.go_to_goal("Near")

    parked.rig.run_for(3.0)
    driving.rig.run_for(3.0)

    assert parked.source.snapshot().temperature_deg_c == IDLE_TEMPERATURE_DEG_C
    driving_deg_c = driving.source.snapshot().temperature_deg_c
    assert driving_deg_c is not None
    assert driving_deg_c > IDLE_TEMPERATURE_DEG_C


def test_snapshot_reports_a_pressed_e_stop_and_stopped_write() -> None:
    setup = Setup()
    setup.rig.controller.raise_estop(5.0)
    setup.environment.stop_writes(5.0)

    snapshot = setup.source.snapshot()

    assert snapshot.e_stop_state is EStopState.PRESSED
    assert snapshot.is_environment_write_stopped is True


def test_extra_snapshot_calls_do_not_change_the_run() -> None:
    quiet, chatty = Setup(seed=7), Setup(seed=7)

    quiet_readings = []
    chatty_readings = []
    for _ in range(20):
        quiet.rig.tick()
        chatty.rig.tick()
        for _ in range(5):
            chatty.source.snapshot()
        quiet_readings.append(quiet.source.snapshot())
        chatty_readings.append(chatty.source.snapshot())

    assert quiet_readings == chatty_readings
    assert len({reading.environment for reading in quiet_readings}) > 1


def test_snapshot_repeats_the_tick_reading() -> None:
    setup = Setup()
    setup.rig.tick()

    assert setup.source.snapshot().environment == setup.source.snapshot().environment


def test_battery_drain_uses_distance_driven() -> None:
    parked, driving = Setup(), Setup()
    driving.rig.controller.go_to_goal("Near")

    parked.rig.run_for(3.0)
    driving.rig.run_for(3.0)

    assert driving.battery.state_of_charge_percent < parked.battery.state_of_charge_percent


def test_snapshot_before_the_first_step_is_an_error() -> None:
    setup = Setup()
    fresh = RobotTelemetrySource(
        setup.rig.controller,
        setup.rig.body,
        setup.sensors,
        setup.battery,
        setup.docking,
        setup.environment,
        temperature=setup.temperature,
    )

    with pytest.raises(RuntimeError, match="before the first step"):
        fresh.snapshot()


def test_snapshot_lists_the_active_faults_of_navigation_and_sensors() -> None:
    setup = Setup()
    assert setup.source.snapshot().active_fault_names == ()
    setup.rig.controller.block_goal("Near")
    setup.rig.controller.raise_estop(5.0)

    names = setup.source.snapshot().active_fault_names

    assert names == ("GoalBlocked:Near", "EStop")
