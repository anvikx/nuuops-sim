import math
from dataclasses import replace

import pytest
from corridor_scene import START, corridor_segments_mm, corridor_world, scan_segments
from engine_sensor_port import EngineSensorPort
from kinematic_sim_engine import KinematicSimEngine
from navigation_rig import TICK_S, NavigationRig
from sensing_helpers import make_laser

from nuuops_sim.event import (
    ArrivedAtPoint,
    DockingStateChanged,
    FailedGoingToPoint,
    GoingToPoint,
    Stopped,
    Stopping,
)
from nuuops_sim.model import (
    ChargeState,
    Dock,
    DockingState,
    ForcedDockingState,
    Pose,
    RobotBodySpec,
    Twist,
    wrap_deg,
)
from nuuops_sim.service import BatteryModel, DockingController
from nuuops_sim.service.docking_controller import UNDOCK_SPEED_MM_S

LASER = make_laser()
SPEC = RobotBodySpec(
    696.0, 500.0, 500.0, 210.0, 140.0, 250.0, 270.0, 300.0, 150.0, 1300.0, (LASER,)
)
DOCK = Dock("Dock1", Pose(4000.0, 0.0, 0.0))
DOCKING_S = 1.0
UNDOCKING_S = 1.0
LIMIT_S = 40.0
REVERSE = Twist(linear_mm_s=-200.0, angular_deg_s=0.0)
# Longer than DOCKING_S, so an approach that was not cut would end in Docked.
HOLD_S = 2.0


class Setup:
    def __init__(self, docks=(DOCK,), battery: BatteryModel | None = None) -> None:
        segments_mm = corridor_segments_mm()
        engine = KinematicSimEngine(START)
        sensors = EngineSensorPort(
            engine, lambda _name, pose: scan_segments(pose, LASER, segments_mm)
        )
        world = replace(corridor_world(), docks=docks)
        self.rig = NavigationRig(world, engine, SPEC, sensors, after_engine=self._after_engine)
        self.battery = battery or BatteryModel(20.0)
        self.docking = DockingController(
            self.rig.controller,
            docks,
            self.battery,
            lambda: self.rig.stamp_us,
            DOCKING_S,
            UNDOCKING_S,
        )
        self.states: list[DockingStateChanged] = []
        self.events: list[object] = []
        self.docking.add_listener(self)
        # Also hear navigation, so events keep the order the ARCL relay sees.
        self.rig.controller.add_listener(self)

    def on_navigation_event(self, event) -> None:
        self.events.append(event)
        if isinstance(event, DockingStateChanged):
            self.states.append(event)

    def _after_engine(self, dt_s: float, _stamp_us: int) -> None:
        self.docking.step(dt_s)

    def run_until_state(self, docking_state: DockingState) -> None:
        for _ in range(round(LIMIT_S / TICK_S)):
            if self.docking.docking_state is docking_state:
                return
            self.rig.tick()


def state_words(setup: Setup) -> list[tuple[DockingState, ChargeState]]:
    return [(event.docking_state, event.charge_state) for event in setup.states]


def test_dock_reports_docked_after_arrival_at_the_dock() -> None:
    setup = Setup()

    setup.docking.dock()
    setup.run_until_state(DockingState.DOCKED)

    assert ArrivedAtPoint in setup.rig.listener.event_types()
    assert state_words(setup) == [
        (DockingState.UNDOCKED, ChargeState.NOT_CHARGING),
        (DockingState.DOCKING, ChargeState.NOT_CHARGING),
        (DockingState.DOCKING, ChargeState.BULK),
        (DockingState.DOCKING, ChargeState.OVERCHARGE),
        (DockingState.DOCKED, ChargeState.OVERCHARGE),
    ]
    assert {event.forced_state for event in setup.states} == {ForcedDockingState.UNFORCED}
    assert setup.rig.engine.true_pose().distance_to(DOCK.pose) <= 100.0


def test_dock_through_the_navigation_port() -> None:
    setup = Setup()

    setup.rig.controller.dock()
    setup.run_until_state(DockingState.DOCKED)

    assert setup.docking.docking_state is DockingState.DOCKED


def test_undock_through_the_navigation_port() -> None:
    setup = Setup()
    setup.docking.dock()
    setup.run_until_state(DockingState.DOCKED)

    setup.rig.controller.undock()

    assert setup.docking.docking_state is DockingState.UNDOCKING


def test_battery_charges_only_once_docked() -> None:
    setup = Setup()
    setup.docking.dock()

    setup.run_until_state(DockingState.DOCKING)

    assert setup.battery.is_docked is False
    setup.run_until_state(DockingState.DOCKED)
    assert setup.battery.is_docked is True


def test_undock_ends_with_stopping_and_stopped() -> None:
    setup = Setup()
    setup.docking.dock()
    setup.run_until_state(DockingState.DOCKED)
    setup.states.clear()

    setup.docking.undock()
    setup.run_until_state(DockingState.UNDOCKED)
    setup.rig.run_until(Stopped, LIMIT_S)

    # ARCL manual 5.97 example: the charger winds down through Float while Undocking.
    assert state_words(setup) == [
        (DockingState.UNDOCKING, ChargeState.OVERCHARGE),
        (DockingState.UNDOCKING, ChargeState.FLOAT),
        (DockingState.UNDOCKING, ChargeState.NOT_CHARGING),
        (DockingState.UNDOCKED, ChargeState.NOT_CHARGING),
    ]
    assert [type(event) for event in setup.events[-3:]] == [
        DockingStateChanged,
        Stopping,
        Stopped,
    ]
    assert setup.battery.is_docked is False


def test_undock_drives_straight_off_the_dock() -> None:
    # The charge contacts are at the back, so the robot backs onto the dock and leaves it
    # forward, on its docked heading.
    setup = Setup()
    setup.docking.dock()
    setup.run_until_state(DockingState.DOCKED)
    docked = setup.rig.engine.true_pose()
    setup.rig.listener.events.clear()

    setup.docking.undock()
    setup.rig.run_until(Stopped, LIMIT_S)

    pose = setup.rig.engine.true_pose()
    heading_rad = math.radians(docked.heading_deg)
    dx_mm = pose.x_mm - docked.x_mm
    dy_mm = pose.y_mm - docked.y_mm
    forward_mm = dx_mm * math.cos(heading_rad) + dy_mm * math.sin(heading_rad)
    sideways_mm = -dx_mm * math.sin(heading_rad) + dy_mm * math.cos(heading_rad)
    assert forward_mm > UNDOCK_SPEED_MM_S * UNDOCKING_S / 2
    assert abs(sideways_mm) < 10.0
    assert abs(wrap_deg(pose.heading_deg - docked.heading_deg)) < 1.0


def test_stop_during_undock_ends_it_where_the_robot_stands() -> None:
    setup = Setup()
    setup.docking.dock()
    setup.run_until_state(DockingState.DOCKED)
    setup.docking.undock()
    setup.rig.tick()
    setup.rig.listener.events.clear()

    setup.rig.controller.stop()
    setup.rig.run_until(Stopped, LIMIT_S)
    stopped = setup.rig.engine.true_pose()
    setup.rig.run_for(HOLD_S)

    assert setup.docking.docking_state is DockingState.UNDOCKED
    assert setup.rig.engine.true_pose().distance_to(stopped) < 1.0


def test_undock_from_float_skips_overcharge() -> None:
    setup = Setup(battery=BatteryModel(20.0, initial_percent=100.0))
    setup.docking.dock()
    setup.run_until_state(DockingState.DOCKED)
    setup.rig.tick()
    setup.states.clear()

    setup.docking.undock()

    assert state_words(setup) == [
        (DockingState.UNDOCKING, ChargeState.FLOAT),
        (DockingState.UNDOCKING, ChargeState.NOT_CHARGING),
    ]
    assert setup.docking.charge_state is ChargeState.NOT_CHARGING


def test_another_goto_leaves_the_dock() -> None:
    setup = Setup()
    setup.docking.dock()
    setup.run_until_state(DockingState.DOCKED)

    setup.rig.controller.go_to_goal("Far")

    assert setup.docking.docking_state is DockingState.UNDOCKED
    assert setup.battery.is_docked is False


@pytest.mark.parametrize("phase", [DockingState.DOCKING, DockingState.DOCKED])
def test_manual_drive_leaves_the_dock(phase: DockingState) -> None:
    # Keyboard driving sends no navigation event. Without this, NuuOps sees Docked and
    # charging while the robot is away from the dock.
    setup = Setup()
    setup.docking.dock()
    setup.run_until_state(phase)

    for _ in range(round(HOLD_S / TICK_S)):
        setup.rig.controller.drive_velocity(REVERSE)
        setup.rig.tick()

    assert setup.rig.engine.true_pose().distance_to(DOCK.pose) > 100.0
    assert setup.docking.docking_state is DockingState.UNDOCKED
    assert setup.docking.charge_state is ChargeState.NOT_CHARGING
    assert setup.battery.is_docked is False


def test_failed_drive_never_reports_docking() -> None:
    setup = Setup()
    setup.rig.controller.fail_next_drive()

    setup.docking.dock()

    assert FailedGoingToPoint in setup.rig.listener.event_types()
    assert state_words(setup) == [(DockingState.UNDOCKED, ChargeState.NOT_CHARGING)]
    assert GoingToPoint in setup.rig.listener.event_types()
    setup.rig.run_for(2.0)
    assert setup.docking.docking_state is DockingState.UNDOCKED


def test_dock_without_a_map_dock_is_an_error() -> None:
    setup = Setup(docks=())

    with pytest.raises(ValueError, match="no dock"):
        setup.docking.dock()


def test_docked_charge_moves_from_overcharge_to_float_when_battery_is_full() -> None:
    # A real robot floats once full (vault arcl_commands.md:604). Overcharge forever
    # would tell NuuOps the robot still charges after it is full.
    setup = Setup(battery=BatteryModel(20.0, initial_percent=99.99, charge_percent_per_s=1.0))
    setup.docking.dock()
    setup.run_until_state(DockingState.DOCKED)
    assert setup.docking.charge_state is ChargeState.OVERCHARGE
    setup.states.clear()

    for _ in range(5):
        # RobotTelemetrySource owns the battery step in the real tick, not this rig.
        setup.battery.step(TICK_S, 0.0)
        setup.rig.tick()

    assert state_words(setup) == [(DockingState.DOCKED, ChargeState.FLOAT)]
    assert setup.docking.charge_state is ChargeState.FLOAT


def test_float_resets_after_undock_and_redock() -> None:
    setup = Setup(battery=BatteryModel(20.0, initial_percent=100.0))
    setup.docking.dock()
    setup.run_until_state(DockingState.DOCKED)
    setup.rig.tick()
    assert setup.docking.charge_state is ChargeState.FLOAT

    setup.docking.undock()
    setup.run_until_state(DockingState.UNDOCKED)

    assert setup.docking.charge_state is ChargeState.NOT_CHARGING
