import logging
from collections.abc import Sequence
from typing import assert_never

from nuuops_sim.config import (
    BlindLaserFault,
    BlockGoalFault,
    DelayArnetOutputFault,
    DelayOutputFault,
    DropConnectionFault,
    DropNextLinesFault,
    FailNextDriveFault,
    FaultBody,
    ForceLocalizationScoreFault,
    FreezeLaserFault,
    RaiseEstopFault,
    ReorderNextLinesFault,
    RepeatScanReplyFault,
    ScheduledFault,
    StallTelemetryFault,
    StepBackClockFault,
)
from nuuops_sim.scenario.applied_fault import AppliedFault
from nuuops_sim.scenario.check_evaluator import CheckEvaluator
from nuuops_sim.scenario.check_outcome import CheckOutcome
from nuuops_sim.scenario.fault_targets import FaultTargets
from nuuops_sim.scenario.scenario_result import ScenarioResult
from nuuops_sim.scenario.virtual_time import US_PER_SECOND

_LOG = logging.getLogger(__name__)


class ScenarioRunner:
    """Applies faults on virtual time and decides checks. The caller registers the evaluators
    as ARCL line listeners.
    """

    def __init__(
        self,
        scenario_name: str,
        faults: Sequence[ScheduledFault],
        targets: FaultTargets,
        evaluators: Sequence[CheckEvaluator],
    ) -> None:
        self._scenario_name = scenario_name
        # sorted() is stable: faults with the same at_s keep their file order.
        self._pending_faults = sorted(faults, key=lambda fault: fault.at_s)
        self._arcl = targets.arcl
        self._sensor = targets.sensor
        self._navigation = targets.navigation
        self._mqtt = targets.mqtt
        self._arnet = targets.arnet
        self._evaluators = tuple(evaluators)
        self._outcomes: dict[int, CheckOutcome] = {}
        self._reported_failures: dict[str, CheckOutcome] = {}
        self._applied: list[AppliedFault] = []
        self._injected: list[FaultBody] = []

    def inject_fault(self, body: FaultBody) -> None:
        """Queue a fault from outside the tick loop (the control API). It waits for the next
        apply_due_faults, so it lands at a tick start like a scheduled one and tick order stays
        deterministic.
        """
        self._injected.append(body)

    def apply_due_faults(self, now_us: int) -> None:
        self._apply_injected(now_us)
        while self._pending_faults:
            fault = self._pending_faults[0]
            if round(fault.at_s * US_PER_SECOND) > now_us:
                return
            self._pending_faults.pop(0)
            self._apply(fault.body)
            self._applied.append(AppliedFault(now_us, fault))

    def _apply_injected(self, now_us: int) -> None:
        injected, self._injected = self._injected, []
        for body in injected:
            self._apply(body)
            self._applied.append(
                AppliedFault(now_us, ScheduledFault(at_s=now_us / US_PER_SECOND, body=body))
            )

    def applied_faults(self) -> tuple[AppliedFault, ...]:
        return tuple(self._applied)

    def evaluate_checks(self, now_us: int) -> None:
        for index, evaluator in enumerate(self._evaluators):
            outcome = evaluator.evaluate(now_us)
            if outcome is not None:
                self._outcomes[index] = outcome

    def is_finished(self, now_us: int) -> bool:
        self.evaluate_checks(now_us)
        # With no checks nothing can decide the run: 0 == 0 would end it after one tick.
        if not self._evaluators:
            return False
        return len(self._outcomes) == len(self._evaluators)

    def report_failure(self, check_name: str, reason: str, now_us: int) -> None:
        """Fails the result for a rule that no scenario check covers. It does not end the run.

        Only the first report of a check name counts, so the result names the first cause.
        """
        self._reported_failures.setdefault(
            check_name,
            CheckOutcome(
                check_name=check_name, is_passed=False, reason=reason, decided_at_us=now_us
            ),
        )

    def result(self) -> ScenarioResult:
        outcomes = tuple(self._outcomes[index] for index in sorted(self._outcomes))
        return ScenarioResult(self._scenario_name, (*outcomes, *self._reported_failures.values()))

    def _apply(self, body: FaultBody) -> None:
        # One helper per fault target keeps each match small as the fault list grows.
        match body:
            case (
                DropConnectionFault()
                | DelayOutputFault()
                | DropNextLinesFault()
                | ReorderNextLinesFault()
            ):
                self._apply_arcl(body)
            case ForceLocalizationScoreFault() | BlindLaserFault() | FreezeLaserFault():
                self._apply_sensor(body)
            case BlockGoalFault() | FailNextDriveFault() | RaiseEstopFault():
                self._apply_navigation(body)
            case StallTelemetryFault() | StepBackClockFault():
                self._apply_mqtt(body)
            case RepeatScanReplyFault() | DelayArnetOutputFault():
                self._apply_arnet(body)
            case _:
                assert_never(body)

    def _apply_arcl(
        self,
        body: DropConnectionFault | DelayOutputFault | DropNextLinesFault | ReorderNextLinesFault,
    ) -> None:
        match body:
            case DropConnectionFault():
                self._arcl.drop_connection()
            case DelayOutputFault(delay_ms=delay_ms, duration_s=duration_s):
                self._arcl.delay_output(delay_ms, duration_s)
            case DropNextLinesFault(count=count):
                self._arcl.drop_next_lines(count)
            case ReorderNextLinesFault(count=count):
                self._arcl.reorder_next_lines(count)
            case _:
                assert_never(body)

    def _apply_sensor(
        self, body: ForceLocalizationScoreFault | BlindLaserFault | FreezeLaserFault
    ) -> None:
        match body:
            case ForceLocalizationScoreFault(score=score, hold_s=hold_s):
                self._sensor.force_localization_score(score, hold_s)
            case BlindLaserFault(laser_name=laser_name, hold_s=hold_s):
                self._sensor.blind_laser(laser_name, hold_s)
            case FreezeLaserFault(laser_name=laser_name, hold_s=hold_s):
                self._sensor.freeze_laser(laser_name, hold_s)
            case _:
                assert_never(body)

    def _apply_navigation(
        self, body: BlockGoalFault | FailNextDriveFault | RaiseEstopFault
    ) -> None:
        match body:
            case BlockGoalFault(goal_name=goal_name):
                self._navigation.block_goal(goal_name)
            case FailNextDriveFault():
                self._navigation.fail_next_drive()
            case RaiseEstopFault(hold_s=hold_s):
                self._navigation.raise_estop(hold_s)
            case _:
                assert_never(body)

    def _apply_mqtt(self, body: StallTelemetryFault | StepBackClockFault) -> None:
        if self._mqtt is None:
            # A fault from POST /faults must not end the run, so it is only logged.
            _LOG.warning("Fault %s needs --mqtt-url, ignored", body.type)
            return

        match body:
            case StallTelemetryFault(hold_s=hold_s):
                self._mqtt.stall_telemetry(hold_s)
            case StepBackClockFault(step_ms=step_ms):
                self._mqtt.step_back_clock(step_ms)
            case _:
                assert_never(body)

    def _apply_arnet(self, body: RepeatScanReplyFault | DelayArnetOutputFault) -> None:
        if self._arnet is None:
            # A fault from POST /faults must not end the run, so it is only logged.
            _LOG.warning("Fault %s needs --arnet-port, ignored", body.type)
            return

        match body:
            case RepeatScanReplyFault(laser_name=laser_name, count=count):
                self._arnet.repeat_scan_reply(laser_name, count)
            case DelayArnetOutputFault(delay_ms=delay_ms, duration_s=duration_s):
                self._arnet.delay_output(delay_ms, duration_s)
            case _:
                assert_never(body)
