from dataclasses import dataclass

from nuuops_sim.scenario.check_outcome import CheckOutcome

EXIT_CODE_ALL_PASSED = 0
EXIT_CODE_ANY_FAILED = 1


@dataclass(frozen=True)
class ScenarioResult:
    scenario_name: str
    outcomes: tuple[CheckOutcome, ...]

    def exit_code(self) -> int:
        if all(outcome.is_passed for outcome in self.outcomes):
            return EXIT_CODE_ALL_PASSED
        return EXIT_CODE_ANY_FAILED
