from enum import StrEnum
from typing import assert_never

from nuuops_sim.event.arrived import Arrived
from nuuops_sim.event.arrived_at_point import ArrivedAtPoint
from nuuops_sim.event.docking_state_changed import DockingStateChanged
from nuuops_sim.event.e_stop_changed import EStopChanged
from nuuops_sim.event.failed_going_to import FailedGoingTo
from nuuops_sim.event.going_to import GoingTo
from nuuops_sim.event.going_to_point import GoingToPoint
from nuuops_sim.event.interrupted import Interrupted
from nuuops_sim.event.interruptible_activity import InterruptibleActivity
from nuuops_sim.event.navigation_event import NavigationEvent
from nuuops_sim.event.patrol_finished import PatrolFinished
from nuuops_sim.event.patrol_started import PatrolStarted
from nuuops_sim.event.stopped import Stopped
from nuuops_sim.event.stopping import Stopping
from nuuops_sim.model.e_stop_state import EStopState
from nuuops_sim.model.goal import Goal
from nuuops_sim.model.patrol_mode import PatrolMode
from nuuops_sim.model.pose import Pose
from nuuops_sim.model.robot_activity import RobotActivity
from nuuops_sim.model.robot_telemetry import RobotTelemetry
from nuuops_sim.model.route import Route
from nuuops_sim.protocol import arcl_line_prefixes as prefixes

_E_STOP_LINES = {
    EStopState.PRESSED: prefixes.E_STOP_PRESSED,
    EStopState.RELEASED: prefixes.E_STOP_RELIEVED,
}


# The vault does not say what an idle robot reports. "Stopped" is the last line it sends after
# any stop, so it is the closest documented resting state. A test checks every activity is here.
_STATUS_WORDS = {
    RobotActivity.IDLE: prefixes.STOPPED,
    RobotActivity.STOPPED: prefixes.STOPPED,
    RobotActivity.GOING_TO_GOAL: prefixes.GOING_TO,
    RobotActivity.GOING_TO_POINT: prefixes.GOING_TO_POINT,
    RobotActivity.PATROLLING: prefixes.PATROLLING_ROUTE,
    RobotActivity.DRIVING: prefixes.DRIVING_TO,
    RobotActivity.STOPPING: prefixes.STOPPING,
    RobotActivity.ARRIVED: prefixes.ARRIVED_AT,
    RobotActivity.INTERRUPTED: prefixes.INTERRUPTED,
    RobotActivity.FAILED: prefixes.FAILED_GOING_TO_GOAL,
}


class ArclLineFormatter:
    """Turns typed events and replies into ARCL text lines. Only place that knows the wording."""

    def format_event(self, event: NavigationEvent) -> str:
        match event:
            case GoingTo() | GoingToPoint() | PatrolStarted():
                return self.format_activity(event)
            case Arrived() | ArrivedAtPoint() | FailedGoingTo() | PatrolFinished():
                return self._format_outcome(event)
            case Interrupted() | Stopping() | Stopped():
                return self._format_stop_step(event)
            case DockingStateChanged() | EStopChanged():
                return self._format_robot_state(event)
            case _:
                assert_never(event)

    def format_activity(self, activity: InterruptibleActivity) -> str:
        """Public because an Interrupted line repeats the activity line it cuts off."""
        match activity:
            case GoingTo(goal_name=goal_name):
                return f"{prefixes.GOING_TO} {goal_name}"
            case GoingToPoint(target=target):
                return f"{prefixes.GOING_TO_POINT} {self._format_point(target)}"
            case PatrolStarted(route_name=route_name, patrol_mode=patrol_mode):
                return self._format_patrol(route_name, patrol_mode)
            case _:
                assert_never(activity)

    def goal_list(self, goals: list[Goal]) -> list[str]:
        goal_lines = [f"{prefixes.GOAL_ENTRY} {goal.name}" for goal in goals]
        return [*goal_lines, prefixes.END_OF_GOALS]

    def route_list(self, routes: list[Route]) -> list[str]:
        route_lines = [f"{prefixes.ROUTE_ENTRY} {route.name}" for route in routes]
        return [prefixes.ROUTES_HEADER, *route_lines, prefixes.END_OF_ROUTES]

    def unknown_command(self) -> str:
        return prefixes.UNKNOWN_COMMAND

    def format_status(self, telemetry: RobotTelemetry) -> tuple[str, ...]:
        """Lines of the status reply, in the order the real robot sends them."""
        status_text = self._status_text(telemetry)
        temperature_deg_c = telemetry.temperature_deg_c
        temperature = (
            prefixes.NO_TEMPERATURE_READING
            if temperature_deg_c is None
            else round(temperature_deg_c)
        )
        pose = telemetry.pose
        return (
            f"{prefixes.EXTENDED_STATUS} {status_text}",
            f"{prefixes.STATUS} {status_text}",
            f"{prefixes.STATE_OF_CHARGE} {telemetry.state_of_charge_percent:.1f}",
            f"{prefixes.LOCATION} {self._format_pose(pose)}",
            f"{prefixes.LOCALIZATION_SCORE} {telemetry.localization_score:.6f}",
            f"{prefixes.TEMPERATURE} {temperature}",
        )

    def command_error(self, reason: str) -> str:
        return f"{prefixes.COMMAND_ERROR_DESCRIPTION} {reason}"

    def _format_outcome(
        self, event: Arrived | ArrivedAtPoint | FailedGoingTo | PatrolFinished
    ) -> str:
        match event:
            case Arrived(goal_name=goal_name):
                return f"{prefixes.ARRIVED_AT} {goal_name}"
            case ArrivedAtPoint(target=target):
                return f"{prefixes.ARRIVED_AT_POINT} {self._format_pose(target)}"
            case FailedGoingTo(goal_name=goal_name):
                return f"{prefixes.ERROR} {prefixes.FAILED_GOING_TO_GOAL} {goal_name}"
            case PatrolFinished(route_name=route_name):
                return f"{prefixes.FINISHED_PATROLLING_ROUTE} {route_name}"
            case _:
                assert_never(event)

    def _format_stop_step(self, event: Interrupted | Stopping | Stopped) -> str:
        match event:
            case Interrupted(interrupted_activity=interrupted_activity):
                return f"{prefixes.INTERRUPTED} {self.format_activity(interrupted_activity)}"
            case Stopping():
                return prefixes.STOPPING
            case Stopped():
                return prefixes.STOPPED
            case _:
                assert_never(event)

    def _format_robot_state(self, event: DockingStateChanged | EStopChanged) -> str:
        match event:
            case DockingStateChanged():
                return self._format_docking_state(event)
            case EStopChanged(e_stop_state=e_stop_state):
                return _E_STOP_LINES[e_stop_state]
            case _:
                assert_never(event)

    def _format_patrol(self, route_name: str, patrol_mode: PatrolMode) -> str:
        match patrol_mode:
            case PatrolMode.ONCE:
                return f"{prefixes.PATROLLING_ROUTE} {route_name} {prefixes.ONCE_SUFFIX}"
            case PatrolMode.REPEATED:
                return f"{prefixes.PATROLLING_ROUTE} {route_name}"
            case _:
                assert_never(patrol_mode)

    def _status_text(self, telemetry: RobotTelemetry) -> str:
        words = self._status_words(telemetry.activity)
        if telemetry.activity_target_name is None:
            return words

        return f"{words} {telemetry.activity_target_name}"

    def _status_words(self, activity: RobotActivity) -> str:
        return _STATUS_WORDS[activity]

    def _format_point(self, pose: Pose) -> str:
        # vault arcl_commands.md:289: the real robot echoes x and y only.
        return f"{round(pose.x_mm)} {round(pose.y_mm)}"

    def _format_docking_state(self, event: DockingStateChanged) -> str:
        docking_word = self._wire_word(prefixes.DOCKING_STATE_WORDS, event.docking_state)
        forced_word = self._wire_word(prefixes.FORCED_STATE_WORDS, event.forced_state)
        charge_word = self._wire_word(prefixes.CHARGE_STATE_WORDS, event.charge_state)
        return (
            f"{prefixes.DOCKING_STATE} {docking_word} "
            f"{prefixes.FORCED_STATE} {forced_word} "
            f"{prefixes.CHARGE_STATE} {charge_word}"
        )

    def _format_pose(self, pose: Pose) -> str:
        # round, not int(): truncation would move a 99.9 mm target to 99 mm.
        return f"{round(pose.x_mm)} {round(pose.y_mm)} {round(pose.heading_deg)}"

    def _wire_word[State: StrEnum](self, words: dict[State, str], state: State) -> str:
        word = words.get(state)
        if word is None:
            msg = f"{state!r} has no ARCL wire word on the real robot"
            raise ValueError(msg)

        return word
