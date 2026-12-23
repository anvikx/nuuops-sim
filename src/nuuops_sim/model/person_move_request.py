from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class PersonMoveRequest:
    """Walk keys a person holds, as map axis signs: 1 toward plus, -1 toward minus, 0 none."""

    x_sign: int
    y_sign: int

    @property
    def is_released(self) -> bool:
        return self.x_sign == 0 and self.y_sign == 0
