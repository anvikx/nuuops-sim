"""ARCL doTask tasks the sim runs. The label is the task text as sent, for the reply lines."""

from nuuops_sim.model.delta_heading_task import DeltaHeadingTask
from nuuops_sim.model.move_task import MoveTask
from nuuops_sim.model.set_heading_task import SetHeadingTask

type RobotTask = MoveTask | SetHeadingTask | DeltaHeadingTask
