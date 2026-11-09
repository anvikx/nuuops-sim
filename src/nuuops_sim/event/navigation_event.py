from nuuops_sim.event.arrived import Arrived
from nuuops_sim.event.arrived_at_point import ArrivedAtPoint
from nuuops_sim.event.docking_state_changed import DockingStateChanged
from nuuops_sim.event.e_stop_changed import EStopChanged
from nuuops_sim.event.failed_going_to import FailedGoingTo
from nuuops_sim.event.failed_going_to_point import FailedGoingToPoint
from nuuops_sim.event.going_to import GoingTo
from nuuops_sim.event.going_to_point import GoingToPoint
from nuuops_sim.event.interrupted import Interrupted
from nuuops_sim.event.patrol_finished import PatrolFinished
from nuuops_sim.event.patrol_started import PatrolStarted
from nuuops_sim.event.stopped import Stopped
from nuuops_sim.event.stopping import Stopping

# A union, not a base class, so mypy checks `match` over it for exhaustiveness.
type NavigationEvent = (
    GoingTo
    | GoingToPoint
    | Arrived
    | ArrivedAtPoint
    | FailedGoingTo
    | FailedGoingToPoint
    | Interrupted
    | Stopping
    | Stopped
    | PatrolStarted
    | PatrolFinished
    | DockingStateChanged
    | EStopChanged
)
