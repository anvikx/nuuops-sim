from typing import Annotated

from pydantic import Field, StrictFloat

from nuuops_sim.config.sourced_float import SourcedFloat


class PositiveSourcedFloat(SourcedFloat):
    value: Annotated[StrictFloat, Field(gt=0)] | None = None
