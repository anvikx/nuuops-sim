class UnknownObstacleError(Exception):
    """No obstacle with this id is in the world."""

    def __init__(self, obstacle_id: str) -> None:
        super().__init__(f"no obstacle with id {obstacle_id!r}")
        self.obstacle_id = obstacle_id
