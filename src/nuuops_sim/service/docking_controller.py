from collections.abc import Callable

from nuuops_sim.event import (
    ArrivedAtPoint,
    DockingStateChanged,
    FailedGoingToPoint,
    GoingTo,
    GoingToPoint,
    Interrupted,
    NavigationEvent,
    NavigationEventListener,
    PatrolStarted,
    Stopped,
    Stopping,
)
from nuuops_sim.model import (
    ChargeState,
    Dock,
    DockingState,
    ForcedDockingState,
    Pose,
    RobotActivity,
)
from nuuops_sim.service.battery_model import BatteryModel
from nuuops_sim.service.navigation_controller import NavigationController

# Assumed: the map holds no dock approach time. The real robot drives in and out slowly.
ASSUMED_DOCKING_DURATION_S = 5.0
ASSUMED_UNDOCKING_DURATION_S = 5.0
TIME_TOLERANCE_S = 1e-9

# Charge words follow the vault dock example (arcl_commands.md:175-178, 197-199):
# Docking is Bulk, Docked is Overcharge, Undocking is Float, Undocked is Not.
_STATES_AT = {
    DockingState.UNDOCKED: ChargeState.NOT_CHARGING,
    DockingState.DOCKING: ChargeState.BULK,
    DockingState.DOCKED: ChargeState.OVERCHARGE,
    DockingState.UNDOCKING: ChargeState.FLOAT,
}


class DockingController(NavigationEventListener):
    """Dock and undock: a normal drive to the map dock, then the ARCL DockingState sequence.

    It listens to navigation events and drives through NavigationController.go_to_point, so
    NavigationController does not know about docking. The robot counts as docked, and the
    battery charges, only from the Docked state. Any later drive undocks at once.
    """

    def __init__(
        self,
        navigation: NavigationController,
        docks: tuple[Dock, ...],
        battery: BatteryModel,
        stamp_us_source: Callable[[], int],
        docking_duration_s: float = ASSUMED_DOCKING_DURATION_S,
        undocking_duration_s: float = ASSUMED_UNDOCKING_DURATION_S,
    ) -> None:
        self._navigation = navigation
        self._docks = docks
        self._battery = battery
        self._stamp_us_source = stamp_us_source
        self._docking_duration_s = docking_duration_s
        self._undocking_duration_s = undocking_duration_s
        self._listeners: list[NavigationEventListener] = []
        self._docking_state = DockingState.UNDOCKED
        self._dock_pose: Pose | None = None
        self._remaining_s: float | None = None
        self._is_floating = False
        navigation.add_listener(self)
        navigation.set_dock_handler(self.dock)

    @property
    def docking_state(self) -> DockingState:
        return self._docking_state

    @property
    def forced_docking_state(self) -> ForcedDockingState:
        return ForcedDockingState.UNFORCED

    @property
    def charge_state(self) -> ChargeState:
        if self._is_floating:
            return ChargeState.FLOAT
        return _STATES_AT[self._docking_state]

    def add_listener(self, listener: NavigationEventListener) -> None:
        self._listeners.append(listener)

    def dock(self) -> None:
        if not self._docks:
            msg = "the map has no dock"
            raise ValueError(msg)

        self._emit_state()
        if self._docking_state in (DockingState.DOCKED, DockingState.DOCKING):
            return

        self._dock_pose = None
        pose = self._docks[0].pose
        self._navigation.go_to_point(pose)
        # An at once failure (no path, E-stop) has already ended the drive.
        if self._navigation.activity is RobotActivity.GOING_TO_POINT:
            self._dock_pose = pose

    def undock(self) -> None:
        if self._docking_state is not DockingState.DOCKED:
            self._emit_state()
            return

        self._battery.is_docked = False
        self._remaining_s = self._undocking_duration_s
        self._set_state(DockingState.UNDOCKING)

    def step(self, dt_s: float) -> None:
        """Count the dock approach or the undock time. Runs after the sensor step."""
        self._leave_dock_when_driven()
        self._float_when_full()
        if self._remaining_s is None:
            return

        self._remaining_s -= dt_s
        if self._remaining_s > TIME_TOLERANCE_S:
            return

        self._remaining_s = None
        if self._docking_state is DockingState.DOCKING:
            self._battery.is_docked = True
            self._set_state(DockingState.DOCKED)
            return

        self._set_state(DockingState.UNDOCKED)
        # The real robot ends an undock with Stopping and Stopped (vault arcl_commands.md:198-201).
        self._emit(Stopping(self._stamp_us_source()))
        self._emit(Stopped(self._stamp_us_source()))

    def on_navigation_event(self, event: NavigationEvent) -> None:
        match event:
            case ArrivedAtPoint(target=target) if target == self._dock_pose:
                self._dock_pose = None
                self._remaining_s = self._docking_duration_s
                self._set_state(DockingState.DOCKING)
            case FailedGoingToPoint(target=target) if target == self._dock_pose:
                self._dock_pose = None
            case Interrupted(interrupted_activity=GoingToPoint(target=target)) if (
                target == self._dock_pose
            ):
                self._dock_pose = None
            case GoingTo() | GoingToPoint() | PatrolStarted():
                self._leave_dock()
            case _:
                return

    def _float_when_full(self) -> None:
        """A full battery ends Overcharge: the real robot holds Float while docked (vault :595)."""
        if self._docking_state is not DockingState.DOCKED:
            return
        if self._is_floating or not self._battery.is_full:
            return

        self._is_floating = True
        self._emit_state()

    def _leave_dock_when_driven(self) -> None:
        # Keyboard driving sends no navigation event, so read the activity.
        if self._navigation.activity is RobotActivity.DRIVING:
            self._leave_dock()

    def _leave_dock(self) -> None:
        """Another command moves the robot: it is off the dock, as the real robot does."""
        if self._docking_state is DockingState.UNDOCKED:
            return

        self._battery.is_docked = False
        self._remaining_s = None
        self._set_state(DockingState.UNDOCKED)

    def _set_state(self, docking_state: DockingState) -> None:
        self._docking_state = docking_state
        self._is_floating = False
        self._emit_state()

    def _emit_state(self) -> None:
        self._emit(
            DockingStateChanged(
                self._stamp_us_source(),
                self._docking_state,
                self.forced_docking_state,
                self.charge_state,
            )
        )

    def _emit(self, event: NavigationEvent) -> None:
        for listener in self._listeners:
            listener.on_navigation_event(event)
