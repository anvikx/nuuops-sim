import re

import pytest

from nuuops_sim.model import fault_names

# faultsGet prints the name as a token and inside double quotes (NuuOps FAULT_PATTERN).
SAFE_NAME = re.compile(r'[^\s"]+')


def test_a_subject_with_spaces_and_quotes_stays_one_token() -> None:
    name = fault_names.fault_name_for(fault_names.GOAL_BLOCKED, 'Infront "Of" Dock')

    assert name == "GoalBlocked:Infront__Of__Dock"
    assert SAFE_NAME.fullmatch(name)


@pytest.mark.parametrize(
    "kind",
    [
        fault_names.LOCALIZATION_FORCED,
        fault_names.LASER_BLIND,
        fault_names.GOAL_BLOCKED,
        fault_names.DRIVE_FAILURE_PENDING,
        fault_names.E_STOP,
    ],
)
def test_every_kind_is_a_safe_token(kind: str) -> None:
    assert SAFE_NAME.fullmatch(kind)
