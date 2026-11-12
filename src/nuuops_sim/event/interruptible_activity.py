from nuuops_sim.event.going_to import GoingTo
from nuuops_sim.event.going_to_point import GoingToPoint
from nuuops_sim.event.patrol_started import PatrolStarted
from nuuops_sim.event.task_started import TaskStarted

# The activities a stop or a new command can cut off. ARCL echoes the cut off activity line.
type InterruptibleActivity = GoingTo | GoingToPoint | PatrolStarted | TaskStarted
