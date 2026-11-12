from enum import StrEnum


class RobotActivity(StrEnum):
    """What the robot is doing, as far as the ARCL status text distinguishes."""

    IDLE = "idle"
    GOING_TO_GOAL = "going_to_goal"
    GOING_TO_POINT = "going_to_point"
    PATROLLING = "patrolling"
    DRIVING = "driving"
    STOPPING = "stopping"
    STOPPED = "stopped"
    ARRIVED = "arrived"
    INTERRUPTED = "interrupted"
    FAILED = "failed"
    DOING_TASK = "doing_task"
    TASK_COMPLETED = "task_completed"
    TASK_FAILED = "task_failed"
