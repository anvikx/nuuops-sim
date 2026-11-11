from typing import Self

from pydantic import BaseModel, StrictFloat, model_validator

from nuuops_sim.config.sourced_value_rule import check_value_matches_source
from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG
from nuuops_sim.config.unknown_profile_value_error import UnknownProfileValueError
from nuuops_sim.config.value_source import ValueSource


class SourcedFloat(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    # Strict, because lax mode reads True as 1.0 and a map flag on a number field would pass.
    value: StrictFloat | None = None
    source: ValueSource
    parameter: str | None = None

    @model_validator(mode="after")
    def _check_source(self) -> Self:
        check_value_matches_source(self.value, self.source, self.parameter)
        return self

    def require(self, field_path: str) -> float:
        if self.value is None:
            msg = f"{field_path} is unknown in the robot profile"
            raise UnknownProfileValueError(msg)
        return self.value
