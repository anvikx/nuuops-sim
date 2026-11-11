class DuplicateObstacleError(Exception):
    """An obstacle with this id is already in the world."""

    def __init__(self, obstacle_id: str) -> None:
        super().__init__(f"obstacle id {obstacle_id!r} is in use")
        self.obstacle_id = obstacle_id
