from typing import Annotated

from pydantic import Field

from nuuops_sim.config.sourced_float import SourcedFloat


class PositiveSourcedInt(SourcedFloat):
    value: Annotated[int, Field(gt=0)] | None = None

    def require(self, field_path: str) -> int:
        # The int field above makes pydantic reject 540.5 beams; int() only narrows the type.
        return int(super().require(field_path))
