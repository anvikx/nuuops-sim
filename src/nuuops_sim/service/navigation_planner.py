from nuuops_sim.model import Goal, Pose, Route, WorldModel
from nuuops_sim.service.global_planner import GlobalPlanner
from nuuops_sim.service.laser_hit_mapper import LaserHitMapper
from nuuops_sim.service.planned_path import PlannedPath

MIN_WAYPOINTS = 2


class NavigationPlanner:
    """What navigation needs to know about the world: names, paths, and what the lasers see."""

    def __init__(
        self,
        world: WorldModel,
        global_planner: GlobalPlanner,
        hit_mapper: LaserHitMapper,
    ) -> None:
        self._world = world
        self._global_planner = global_planner
        self._hit_mapper = hit_mapper

    def goal(self, goal_name: str) -> Goal:
        """Raises KeyError for an unknown name."""
        return self._world.goal(goal_name)

    def route(self, route_name: str) -> Route:
        """Raises KeyError for an unknown name."""
        return self._world.route(route_name)

    def plan(self, start: Pose, target: Pose) -> PlannedPath:
        """Raises NoPathError. Static map only."""
        return _anchored(self._global_planner.plan(start, target), start, target)

    def replan(self, start: Pose, target: Pose) -> PlannedPath:
        """Raises NoPathError. The static map plus every laser hit as an obstacle."""
        hits_mm = self._hit_mapper.world_hits_mm(start)
        return _anchored(
            self._global_planner.plan_around_hits(start, target, hits_mm), start, target
        )

    def is_occupied(self, robot_pose: Pose, target: Pose, radius_mm: float) -> bool:
        hits_mm = self._hit_mapper.world_hits_mm(robot_pose)
        gaps_mm = ((hits_mm[:, 0] - target.x_mm) ** 2 + (hits_mm[:, 1] - target.y_mm) ** 2) ** 0.5
        return bool((gaps_mm <= radius_mm).any())


def _anchored(path: PlannedPath, start: Pose, target: Pose) -> PlannedPath:
    """Swap the cell centres at both ends for the true poses.

    Arrival is measured against the target pose. A path that ends on the centre of its cell
    would stop up to 70 mm beside it.
    """
    inner = path.waypoints_mm[1:-1] if len(path.waypoints_mm) >= MIN_WAYPOINTS else ()
    waypoints_mm = ((start.x_mm, start.y_mm), *inner, (target.x_mm, target.y_mm))
    return PlannedPath(waypoints_mm=waypoints_mm, length_mm=path.length_mm)
