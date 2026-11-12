"""doTask <task name> <argument>, with a task the sim runs."""

from dataclasses import dataclass

from nuuops_sim.model.robot_task import RobotTask


@dataclass(frozen=True, slots=True)
class DoTaskCommand:
    command_text: str
    task: RobotTask
