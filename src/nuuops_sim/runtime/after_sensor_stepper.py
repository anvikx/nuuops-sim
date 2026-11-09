from typing import Protocol


class AfterSensorStepper(Protocol):
    """A model that advances after sensors, such as battery, docking or environment."""

    def step(self, dt_s: float) -> None: ...
