from dataclasses import dataclass

MIN_CONFIDENCE = 0.0
MAX_CONFIDENCE = 1.0


@dataclass(frozen=True, slots=True)
class Detection:
    """One camera detection in map coordinates."""

    person_id: str
    x_mm: float
    y_mm: float
    confidence: float

    def __post_init__(self) -> None:
        if not MIN_CONFIDENCE <= self.confidence <= MAX_CONFIDENCE:
            msg = f"confidence must be in [0, 1], got {self.confidence}"
            raise ValueError(msg)
