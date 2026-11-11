class ProgressTimer:
    """Time since the robot last got closer to its goal by a full margin."""

    def __init__(self, timeout_s: float, margin_mm: float) -> None:
        self._timeout_s = timeout_s
        self._margin_mm = margin_mm
        self._best_remaining_mm = 0.0
        self._stalled_s = 0.0

    @property
    def has_expired(self) -> bool:
        return self._stalled_s >= self._timeout_s

    def restart(self, remaining_mm: float) -> None:
        self.rebase(remaining_mm)
        self._stalled_s = 0.0

    def rebase(self, remaining_mm: float) -> None:
        """Measure progress on a new path, but keep the time stalled so far."""
        self._best_remaining_mm = remaining_mm

    def advance(self, dt_s: float, remaining_mm: float) -> None:
        # The best value moves only by a full margin. Jitter of the pose estimate and a creep
        # below the margin per timeout must not keep a stuck robot alive.
        if remaining_mm < self._best_remaining_mm - self._margin_mm:
            self.restart(remaining_mm)
            return

        self._stalled_s += dt_s
