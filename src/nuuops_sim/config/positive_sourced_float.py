from typing import Annotated

from pydantic import Field

from nuuops_sim.config.sourced_float import SourcedFloat


class PositiveSourcedFloat(SourcedFloat):
    value: Annotated[float, Field(gt=0)] | None = None
