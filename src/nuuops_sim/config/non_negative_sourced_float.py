from typing import Annotated

from pydantic import Field, StrictFloat

from nuuops_sim.config.sourced_float import SourcedFloat


class NonNegativeSourcedFloat(SourcedFloat):
    value: Annotated[StrictFloat, Field(ge=0)] | None = None
