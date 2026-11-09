from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class ManualDriveRequest:
    """Drive keys a person holds, as signs: 1 forward or left, -1 back or right, 0 none."""

    linear_sign: int
    angular_sign: int

    @property
    def is_released(self) -> bool:
        return self.linear_sign == 0 and self.angular_sign == 0
