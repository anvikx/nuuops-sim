import pytest
from pydantic import ValidationError

from nuuops_sim.config import ScheduledCommand


def test_accepts_time_zero_and_a_line() -> None:
    command = ScheduledCommand(at_s=0, line="goto Stage")

    assert command.line == "goto Stage"


@pytest.mark.parametrize("fields", [{"at_s": -1, "line": "stop"}, {"at_s": 1, "line": ""}])
def test_rejects_negative_time_and_empty_line(fields: dict[str, object]) -> None:
    with pytest.raises(ValidationError):
        ScheduledCommand.model_validate(fields)
