from nuuops_sim.model import Pose
from nuuops_sim.service.drive_phase import DrivePhase
from nuuops_sim.service.path_cursor import PathCursor
from nuuops_sim.service.planned_path import PlannedPath
from nuuops_sim.service.progress_timer import ProgressTimer


class DriveRun:
    """One leg to one target: the path, how far the robot got, and the failure counters."""

    def __init__(
        self,
        target: Pose,
        goal_name: str | None,
        path: PlannedPath,
        timer: ProgressTimer,
    ) -> None:
        self.target = target
        self.goal_name = goal_name
        self.timer = timer
        self.phase = DrivePhase.FOLLOWING
        self.replans_used = 0
        self.blocked_s = 0.0
        self._path = path
        self._cursor = PathCursor(path)
        timer.restart(self._cursor.remaining_mm(*path.waypoints_mm[0]))

    @property
    def path(self) -> PlannedPath:
        return self._path

    def remaining_mm(self, pose: Pose) -> float:
        return self._cursor.remaining_mm(pose.x_mm, pose.y_mm)

    def replace_path(self, path: PlannedPath, pose: Pose) -> None:
        self._use_path(path)
        self.timer.restart(self.remaining_mm(pose))

    def reroute(self, path: PlannedPath, pose: Pose) -> None:
        """Swap the path but keep the stalled time, so a robot that stays blocked still fails."""
        self._use_path(path)
        self.timer.rebase(self.remaining_mm(pose))

    def _use_path(self, path: PlannedPath) -> None:
        self._path = path
        self._cursor = PathCursor(path)
        self.blocked_s = 0.0
