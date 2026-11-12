import re

import pytest

from nuuops_sim.model.charge_state import ChargeState
from nuuops_sim.model.docking_state import DockingState
from nuuops_sim.model.e_stop_state import EStopState
from nuuops_sim.model.environment_reading import EnvironmentReading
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
    docking_state: DockingState = DockingState.UNDOCKED,
    charge_state: ChargeState = ChargeState.NOT_CHARGING,
) -> RobotTelemetry:
    return RobotTelemetry(
        pose=POSE,
        velocity=Twist(0.0, 0.0),
        localization_score=0.39916,
        state_of_charge_percent=94.7,
        temperature_deg_c=temperature_deg_c,
        docking_state=docking_state,
        forced_docking_state=ForcedDockingState.UNFORCED,
        charge_state=charge_state,
        e_stop_state=EStopState.RELEASED,
        activity=activity,
        activity_target_name=activity_target_name,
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


@pytest.fixture
def formatter() -> ArclLineFormatter:
    return ArclLineFormatter()


def test_status_matches_the_real_robot_reply_in_order(formatter) -> None:
    # vault arcl_commands.md:561-568 (tested on the real robot). The extended line comes first.
    assert formatter.format_status(make_telemetry()) == (
        "ExtendedStatusForHumans: Arrived at Infront Of Dock",
        "Status: Arrived at Infront Of Dock",
        "StateOfCharge: 94.7",
        "Location: 5983 -2582 77",
        "LocalizationScore: 0.399160",
        "Temperature: 49",
    )


def test_missing_temperature_is_sent_as_minus_127(formatter) -> None:
    # vault arcl_commands.md:599 and RobotTelemetry docstring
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
        # Omron expert, robot status during and after doTask, 2026-11-11.
        (RobotActivity.DOING_TASK, "move 1000", "Doing task move 1000"),
        (RobotActivity.TASK_COMPLETED, "move 1000", "Completed doing task move 1000"),
        (RobotActivity.TASK_FAILED, "move 1000", "Failed doing task move 1000"),
    ],
)
def test_status_text_follows_the_activity(formatter, activity, target, expected_status) -> None:
    lines = formatter.format_status(make_telemetry(activity, target))

    assert f"Status: {expected_status}" in lines


def test_every_activity_has_a_status_text(formatter) -> None:
    for activity in RobotActivity:
        lines = formatter.format_status(make_telemetry(activity, "Goal 3"))

        assert lines[1].startswith("Status: ")


# Python port of NuuOps ArclResponseParser.java:34-38 (ONE_LINE_STATUS_PATTERN).
NUUOPS_STATUS_PATTERN = re.compile(
    r"Status:\s+(.+?)\s+(BatteryVoltage|StateOfCharge):\s+([\d.]+)\s+"
    r"Location:\s+(-?\d+)\s+(-?\d+)\s+(-?\d+)"
    r"(?:\s+LocalizationScore:\s+([\d.]+))?\s+"
    r"Temperature:\s+(-?[\d.]+)"
)
DOCKED_STATUS = "DockingState: Docked ForcedState: Unforced ChargeState: Float"


def docked_telemetry(docking_state: DockingState = DockingState.DOCKED) -> RobotTelemetry:
    return make_telemetry(
        docking_state=docking_state, charge_state=ChargeState.FLOAT, temperature_deg_c=45.0
    )


def test_docked_robot_reports_the_docking_states_in_status(formatter) -> None:
    # vault arcl_commands.md:604 (tested on the real robot): the docking words replace the
    # activity words, and the activity target name is dropped.
    lines = formatter.format_status(docked_telemetry())

    assert lines[1] == f"Status: {DOCKED_STATUS}"
    assert lines[0] == f"ExtendedStatusForHumans: {DOCKED_STATUS}"


def test_docked_one_line_status_matches_the_vault_example(formatter) -> None:
    line = formatter.format_one_line_status(docked_telemetry())

    assert line == (
        f"Status: {DOCKED_STATUS} StateOfCharge: 94.7 Location: 5983 -2582 77 Temperature: 45"
    )


@pytest.mark.parametrize(
    "docking_state", [DockingState.DOCKING, DockingState.DOCKED, DockingState.UNDOCKING]
)
def test_docking_states_replace_the_activity_words(formatter, docking_state) -> None:
    text = formatter.format_one_line_status(docked_telemetry(docking_state))

    assert text.startswith("Status: DockingState: ")


def test_undocked_robot_keeps_the_activity_words(formatter) -> None:
    line = formatter.format_one_line_status(make_telemetry())

    assert line.startswith("Status: Arrived at Infront Of Dock ")


@pytest.mark.parametrize("docking_state", list(DockingState))
def test_every_status_reply_matches_the_nuuops_regex(formatter, docking_state) -> None:
    telemetry = make_telemetry(docking_state=docking_state, charge_state=ChargeState.FLOAT)

    one_line = NUUOPS_STATUS_PATTERN.search(formatter.format_one_line_status(telemetry))
    multi_line = NUUOPS_STATUS_PATTERN.search("\n".join(formatter.format_status(telemetry)))

    assert one_line is not None
    assert multi_line is not None
    assert one_line.group(3) == "94.7"
    assert multi_line.group(1) == one_line.group(1)
