import pytest

from nuuops_sim.model.charge_state import ChargeState
from nuuops_sim.model.docking_state import DockingState
from nuuops_sim.model.e_stop_state import EStopState
from nuuops_sim.model.forced_docking_state import ForcedDockingState
from nuuops_sim.model.pose import Pose
from nuuops_sim.model.robot_activity import RobotActivity
from nuuops_sim.model.robot_telemetry import RobotTelemetry
from nuuops_sim.model.twist import Twist
from nuuops_sim.protocol import ArclLineFormatter

POSE = Pose(x_mm=5983.4, y_mm=-2581.6, heading_deg=77.0)


def make_telemetry(
    activity: RobotActivity = RobotActivity.ARRIVED,
    activity_target_name: str | None = "Infront Of Dock",
    temperature_deg_c: float | None = 49.0,
) -> RobotTelemetry:
    return RobotTelemetry(
        pose=POSE,
        velocity=Twist(0.0, 0.0),
        localization_score=0.39916,
        state_of_charge_percent=94.7,
        temperature_deg_c=temperature_deg_c,
        docking_state=DockingState.DOCKED,
        forced_docking_state=ForcedDockingState.UNFORCED,
        charge_state=ChargeState.FLOAT,
        e_stop_state=EStopState.RELEASED,
        activity=activity,
        activity_target_name=activity_target_name,
        active_fault_names=(),
    )


@pytest.fixture
def formatter() -> ArclLineFormatter:
    return ArclLineFormatter()


def test_status_matches_the_real_robot_reply_in_order(formatter) -> None:
    # vault arcl_commands.md:552-559 (tested on the real robot). The extended line comes first.
    assert formatter.format_status(make_telemetry()) == (
        "ExtendedStatusForHumans: Arrived at Infront Of Dock",
        "Status: Arrived at Infront Of Dock",
        "StateOfCharge: 94.7",
        "Location: 5983 -2582 77",
        "LocalizationScore: 0.399160",
        "Temperature: 49",
    )


def test_missing_temperature_is_sent_as_minus_127(formatter) -> None:
    # vault arcl_commands.md:590 and RobotTelemetry docstring
    lines = formatter.format_status(make_telemetry(temperature_deg_c=None))

    assert lines[-1] == "Temperature: -127"


@pytest.mark.parametrize(
    ("activity", "target", "expected_status"),
    [
        (RobotActivity.GOING_TO_GOAL, "Goal 3", "Going to Goal 3"),
        (RobotActivity.GOING_TO_POINT, "100 200", "Going to point 100 200"),
        (RobotActivity.PATROLLING, "Loop", "Patrolling route Loop"),
        (RobotActivity.STOPPING, None, "Stopping"),
        (RobotActivity.STOPPED, None, "Stopped"),
        (RobotActivity.IDLE, None, "Stopped"),
        (RobotActivity.FAILED, "Goal 3", "Failed going to goal Goal 3"),
    ],
)
def test_status_text_follows_the_activity(formatter, activity, target, expected_status) -> None:
    lines = formatter.format_status(make_telemetry(activity, target))

    assert f"Status: {expected_status}" in lines


def test_every_activity_has_a_status_text(formatter) -> None:
    for activity in RobotActivity:
        lines = formatter.format_status(make_telemetry(activity, "Goal 3"))

        assert lines[1].startswith("Status: ")
