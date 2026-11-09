import dataclasses
from typing import assert_never

import pytest

from nuuops_sim.event import (
    Arrived,
    ArrivedAtPoint,
    CommandEvent,
    DockingStateChanged,
    EStopChanged,
    FailedGoingTo,
    FailedGoingToPoint,
    FaultEvent,
    GoingTo,
    GoingToPoint,
    Interrupted,
    NavigationEvent,
    NavigationEventListener,
    PatrolFinished,
    PatrolStarted,
    Stopped,
    Stopping,
)
from nuuops_sim.model import DockingState, EStopState
from nuuops_sim.model.charge_state import ChargeState
from nuuops_sim.model.forced_docking_state import ForcedDockingState
from nuuops_sim.model.patrol_mode import PatrolMode
from nuuops_sim.model.pose import Pose

STAMP_US = 1_500_000
TARGET = Pose(x_mm=100.0, y_mm=200.0, heading_deg=90.0)

ALL_EVENTS: list[NavigationEvent] = [
    GoingTo(STAMP_US, "Stage"),
    GoingToPoint(STAMP_US, TARGET),
    Arrived(STAMP_US, "Stage"),
    ArrivedAtPoint(STAMP_US, TARGET),
    FailedGoingTo(STAMP_US, "Stage", "no path"),
    FailedGoingToPoint(STAMP_US, TARGET, "no path"),
    Interrupted(STAMP_US, GoingTo(STAMP_US, "Stage")),
    Stopping(STAMP_US),
    Stopped(STAMP_US),
    PatrolStarted(STAMP_US, "loop", PatrolMode.ONCE),
    PatrolFinished(STAMP_US, "loop"),
    DockingStateChanged(
        STAMP_US, DockingState.DOCKED, ForcedDockingState.UNFORCED, ChargeState.FLOAT
    ),
    EStopChanged(STAMP_US, EStopState.PRESSED),
]


# One case per event is the point: size limits do not apply to an exhaustive match.
def describe(event: NavigationEvent) -> str:  # noqa: C901, PLR0911, PLR0912
    """Exhaustive on purpose: mypy fails here when a new event lacks a case."""
    match event:
        case GoingTo(goal_name=goal_name):
            return f"going {goal_name}"
        case GoingToPoint():
            return "going point"
        case Arrived(goal_name=goal_name):
            return f"arrived {goal_name}"
        case ArrivedAtPoint():
            return "arrived point"
        case FailedGoingTo(failure_reason=failure_reason):
            return f"failed {failure_reason}"
        case FailedGoingToPoint(failure_reason=failure_reason):
            return f"failed point {failure_reason}"
        case Interrupted():
            return "interrupted"
        case Stopping():
            return "stopping"
        case Stopped():
            return "stopped"
        case PatrolStarted(route_name=route_name):
            return f"patrol start {route_name}"
        case PatrolFinished(route_name=route_name):
            return f"patrol end {route_name}"
        case DockingStateChanged(docking_state=docking_state):
            return f"dock {docking_state}"
        case EStopChanged(e_stop_state=e_stop_state):
            return f"estop {e_stop_state}"
        case _:
            assert_never(event)


def test_every_event_is_described_with_its_facts() -> None:
    descriptions = [describe(event) for event in ALL_EVENTS]

    assert descriptions == [
        "going Stage",
        "going point",
        "arrived Stage",
        "arrived point",
        "failed no path",
        "failed point no path",
        "interrupted",
        "stopping",
        "stopped",
        "patrol start loop",
        "patrol end loop",
        "dock docked",
        "estop pressed",
    ]


@pytest.mark.parametrize("event", ALL_EVENTS)
def test_event_carries_virtual_time(event: NavigationEvent) -> None:
    assert event.stamp_us == STAMP_US


@pytest.mark.parametrize("event", ALL_EVENTS)
def test_event_is_immutable(event: NavigationEvent) -> None:
    with pytest.raises(dataclasses.FrozenInstanceError):
        event.stamp_us = 0  # type: ignore[misc]


def test_events_with_equal_facts_are_equal() -> None:
    assert GoingTo(STAMP_US, "Stage") == GoingTo(STAMP_US, "Stage")
    assert GoingTo(STAMP_US, "Stage") != GoingTo(STAMP_US, "Dock")


def test_point_event_keeps_target_pose() -> None:
    assert GoingToPoint(STAMP_US, TARGET).target is TARGET


def test_docking_state_values() -> None:
    assert [state.value for state in DockingState] == [
        "undocked",
        "docking",
        "docked",
        "undocking",
    ]


def test_e_stop_state_values() -> None:
    assert [state.value for state in EStopState] == ["pressed", "released"]


def test_command_event_records_received_command() -> None:
    event = CommandEvent(STAMP_US, "session-1", "goto Stage")

    assert (event.session_id, event.command_text) == ("session-1", "goto Stage")


def test_fault_event_keeps_detail() -> None:
    event = FaultEvent(STAMP_US, "drop_connection", {"duration_ms": 500})

    assert event.detail["duration_ms"] == 500


def test_listener_receives_event() -> None:
    class RecordingListener(NavigationEventListener):
        def __init__(self) -> None:
            self.received: list[NavigationEvent] = []

        def on_navigation_event(self, event: NavigationEvent) -> None:
            self.received.append(event)

    listener = RecordingListener()
    listener.on_navigation_event(Stopped(STAMP_US))

    assert listener.received == [Stopped(STAMP_US)]


def test_interrupted_keeps_the_cut_off_activity() -> None:
    cut_off_activity = GoingToPoint(STAMP_US, TARGET)

    assert Interrupted(STAMP_US, cut_off_activity).interrupted_activity is cut_off_activity


def test_docking_state_changed_carries_all_three_arcl_facts() -> None:
    event = DockingStateChanged(
        STAMP_US, DockingState.DOCKED, ForcedDockingState.UNFORCED, ChargeState.BULK
    )

    assert (event.docking_state, event.forced_state, event.charge_state) == (
        DockingState.DOCKED,
        ForcedDockingState.UNFORCED,
        ChargeState.BULK,
    )
