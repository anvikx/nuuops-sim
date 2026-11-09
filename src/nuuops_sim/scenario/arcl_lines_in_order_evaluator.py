from typing import override

from nuuops_sim.config import ArclLinesInOrderCheck
from nuuops_sim.scenario.check_evaluator import CheckEvaluator
from nuuops_sim.scenario.check_outcome import CheckOutcome
from nuuops_sim.scenario.virtual_time import US_PER_SECOND


class ArclLinesInOrderEvaluator(CheckEvaluator):
    """Expected lines must appear as a subsequence of the sent lines, within the deadline.

    Match is exact per line: the scenario files hold the full wire text, and a prefix match
    would let "Going to Stage" pass on "Going to Stage 2". The deadline counts from virtual
    time 0, the scenario start, so a late first line fails too. A line stamped after the
    deadline does not count.
    """

    def __init__(self, check_name: str, check: ArclLinesInOrderCheck) -> None:
        self._check_name = check_name
        self._expected_lines = check.lines
        self._deadline_us = round(check.within_s * US_PER_SECOND)
        self._within_s = check.within_s
        self._matched_count = 0
        self._outcome: CheckOutcome | None = None

    @override
    def on_line_sent(self, stamp_us: int, session_id: str, line: str) -> None:
        if self._outcome is not None or stamp_us > self._deadline_us:
            return
        if line != self._expected_lines[self._matched_count]:
            return

        self._matched_count += 1
        if self._matched_count == len(self._expected_lines):
            self._outcome = CheckOutcome(
                self._check_name, is_passed=True, reason="", decided_at_us=stamp_us
            )

    @override
    def evaluate(self, now_us: int) -> CheckOutcome | None:
        if self._outcome is None and now_us > self._deadline_us:
            missing_line = self._expected_lines[self._matched_count]
            reason = f"line {missing_line!r} not sent within {self._within_s:g} s"
            self._outcome = CheckOutcome(
                self._check_name, is_passed=False, reason=reason, decided_at_us=now_us
            )
        return self._outcome
