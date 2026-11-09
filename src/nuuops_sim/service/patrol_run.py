from nuuops_sim.model import PatrolMode, Route


class PatrolRun:
    """Where a patrol stands in its route."""

    def __init__(self, route: Route, mode: PatrolMode) -> None:
        self.route = route
        self.mode = mode
        self._next_index = 0

    def take_next_goal_name(self) -> str | None:
        """None when a one lap patrol has no goal left. A repeated patrol wraps to the start."""
        if self._next_index >= len(self.route.goal_names):
            if self.mode is PatrolMode.ONCE:
                return None
            self._next_index = 0

        goal_name = self.route.goal_names[self._next_index]
        self._next_index += 1
        return goal_name
