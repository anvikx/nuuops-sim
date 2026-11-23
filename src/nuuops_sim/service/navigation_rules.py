from dataclasses import dataclass

from nuuops_sim.config import RobotProfile

HALF = 0.5
# Below these the body counts as standing still. Odometry noise of the real robot is smaller.
DEFAULT_REST_LINEAR_MM_S = 10.0
DEFAULT_REST_ANGULAR_DEG_S = 5.0
# One planner cell: less than this is ramp noise, not progress toward the goal.
DEFAULT_PROGRESS_MARGIN_MM = 100.0
# Assumed: no map or profile value is known. Long enough for the robot to come to rest and
# the scan to show the obstacle, short against SecsToFail.
DEFAULT_REROUTE_DELAY_S = 1.0


@dataclass(frozen=True, slots=True)
class NavigationRules:
    """The numbers navigation decides with, resolved from the profile once."""

    arrival_position_tolerance_mm: float
    arrival_heading_tolerance_deg: float
    seconds_to_fail_s: float
    replan_attempt_limit: int
    goal_occupied_fail_distance_mm: float
    # A hit this close to the goal point means something stands on it. Half the width: the
    # robot cannot sit on the goal when anything is inside its footprint.
    goal_occupied_radius_mm: float
    max_turn_deg_s: float
    turn_deceleration_deg_s2: float
    # Ratio drive is over when no command came for this long, the body watchdog stopped it.
    drive_command_timeout_s: float
    # doTask move: cruise speeds, and how long it may stand blocked before it fails.
    task_move_speed_mm_s: float
    task_reverse_speed_mm_s: float
    task_blocked_fail_s: float
    rest_linear_mm_s: float = DEFAULT_REST_LINEAR_MM_S
    rest_angular_deg_s: float = DEFAULT_REST_ANGULAR_DEG_S
    progress_margin_mm: float = DEFAULT_PROGRESS_MARGIN_MM
    # Time the path must stay blocked before a plan around the laser hits, and between plans.
    reroute_delay_s: float = DEFAULT_REROUTE_DELAY_S


def rules_from_profile(profile: RobotProfile) -> NavigationRules:
    return NavigationRules(
        arrival_position_tolerance_mm=profile.arrival_position_tolerance_mm.require(
            "arrival_position_tolerance_mm"
        ),
        arrival_heading_tolerance_deg=profile.arrival_heading_tolerance_deg.require(
            "arrival_heading_tolerance_deg"
        ),
        seconds_to_fail_s=profile.seconds_to_fail_s.require("seconds_to_fail_s"),
        replan_attempt_limit=profile.replan_attempt_limit.require("replan_attempt_limit"),
        goal_occupied_fail_distance_mm=profile.goal_occupied_fail_distance_mm.require(
            "goal_occupied_fail_distance_mm"
        ),
        goal_occupied_radius_mm=HALF * profile.footprint_width_mm.require("footprint_width_mm"),
        max_turn_deg_s=profile.max_angular_velocity_deg_s.require("max_angular_velocity_deg_s"),
        turn_deceleration_deg_s2=profile.angular_deceleration_deg_s2.require(
            "angular_deceleration_deg_s2"
        ),
        drive_command_timeout_s=profile.watchdog_timeout_s.require("watchdog_timeout_s"),
        task_move_speed_mm_s=profile.task_move_speed_mm_s.require("task_move_speed_mm_s"),
        task_reverse_speed_mm_s=profile.task_reverse_speed_mm_s.require("task_reverse_speed_mm_s"),
        task_blocked_fail_s=profile.task_blocked_fail_s.require("task_blocked_fail_s"),
    )
