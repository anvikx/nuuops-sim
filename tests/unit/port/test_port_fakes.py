import dataclasses

import numpy as np
import pytest
from port_fakes import (
    FakeBodyPort,
    FakeNavigationPort,
    FakeSensorPort,
    FakeTelemetryPort,
)

from nuuops_sim.event import NavigationEvent, NavigationEventListener
from nuuops_sim.model import (
    ChargeState,
    DockingState,
    EnvironmentReading,
    EStopState,
    ForcedDockingState,
    LaserScan,
    LocalizationEstimate,
    Odometry,
    PatrolMode,
    Pose,
    RobotActivity,
    RobotTelemetry,
    Twist,
)

POSE = Pose(1000, 2000, 90)
TWIST = Twist(100, 5)


class SilentListener(NavigationEventListener):
    def on_navigation_event(self, event: NavigationEvent) -> None:
        pass


def make_telemetry() -> RobotTelemetry:
    return RobotTelemetry(
        pose=POSE,
        velocity=TWIST,
        localization_score=0.9,
        state_of_charge_percent=80.0,
        temperature_deg_c=None,
        docking_state=DockingState.UNDOCKED,
        forced_docking_state=ForcedDockingState.UNFORCED,
        charge_state=ChargeState.NOT_CHARGING,
        e_stop_state=EStopState.RELEASED,
        activity=RobotActivity.IDLE,
        activity_target_name=None,
        active_fault_names=(),
        environment=EnvironmentReading(
            co2_ppm=420.0,
            temperature_deg_c=21.0,
            relative_humidity_percent=40.0,
            voc_index=100.0,
            sound_level_dba=45.0,
        ),
        is_environment_write_stopped=False,
    )


def test_sensor_fake_raises_key_error_for_unknown_laser():
    scan = LaserScan("front", 1, np.zeros(2), np.ones(2))
    estimate = LocalizationEstimate(POSE, 1.0, 10.0, 1.0)
    sensors = FakeSensorPort({"front": scan}, estimate)
    assert sensors.latest_scan("front") is scan
    assert sensors.localization() == estimate
    assert sensors.detections() == ()
    with pytest.raises(KeyError):
        sensors.latest_scan("rear")


def test_body_fake_records_commands_and_stops():
    body = FakeBodyPort(Odometry(POSE, TWIST, 0.0))
    body.command_velocity(TWIST)
    body.stop()
    assert body.commanded == [TWIST]
    assert body.stop_count == 1
    assert body.odometry().pose == POSE


def test_navigation_fake_records_calls_in_order():
    navigation = FakeNavigationPort()
    listener = SilentListener()
    navigation.add_listener(listener)
    navigation.go_to_goal("g_1")
    navigation.patrol("route_1", PatrolMode.ONCE)
    navigation.cancel()
    assert navigation.listeners == [listener]
    assert navigation.calls == [
        ("go_to_goal", ("g_1",)),
        ("patrol", ("route_1", PatrolMode.ONCE)),
        ("cancel", ()),
    ]


def test_telemetry_fake_returns_its_snapshot():
    telemetry = make_telemetry()
    assert FakeTelemetryPort(telemetry).snapshot() is telemetry


def test_telemetry_rejects_state_of_charge_over_100_percent():
    with pytest.raises(ValueError, match="state_of_charge_percent"):
        dataclasses.replace(make_telemetry(), state_of_charge_percent=100.1)
