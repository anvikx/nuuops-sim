from typing import Annotated

from pydantic import Field

from nuuops_sim.config.sourced_float import SourcedFloat


class NonNegativeSourcedFloat(SourcedFloat):
    value: Annotated[float, Field(ge=0)] | None = None
