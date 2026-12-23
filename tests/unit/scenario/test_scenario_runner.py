import pytest

from nuuops_sim.config import (
    ArclLinesInOrderCheck,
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
from nuuops_sim.port.arcl_fault_target import ArclFaultTarget
from nuuops_sim.port.arnet_fault_target import ArnetFaultTarget
from nuuops_sim.port.mqtt_fault_target import MqttFaultTarget
from nuuops_sim.port.navigation_fault_target import NavigationFaultTarget
from nuuops_sim.port.sensor_fault_target import SensorFaultTarget
from nuuops_sim.scenario.arcl_lines_in_order_evaluator import ArclLinesInOrderEvaluator
from nuuops_sim.scenario.fault_targets import FaultTargets
from nuuops_sim.scenario.scenario_runner import ScenarioRunner

US = 1_000_000
SESSION = "client-1"


class RecordingPorts(ArclFaultTarget, SensorFaultTarget, NavigationFaultTarget, MqttFaultTarget):
    def __init__(self) -> None:
        self.calls: list[tuple[object, ...]] = []

    def drop_connection(self) -> None:
        self.calls.append(("drop_connection",))

    def delay_output(self, delay_ms: int, duration_s: float) -> None:
        self.calls.append(("delay_output", delay_ms, duration_s))

    def drop_next_lines(self, count: int) -> None:
        self.calls.append(("drop_next_lines", count))

    def reorder_next_lines(self, count: int) -> None:
        self.calls.append(("reorder_next_lines", count))

    def force_localization_score(self, score: float, hold_s: float) -> None:
        self.calls.append(("force_localization_score", score, hold_s))

    def blind_laser(self, laser_name: str, hold_s: float) -> None:
        self.calls.append(("blind_laser", laser_name, hold_s))

    def freeze_laser(self, laser_name: str, hold_s: float) -> None:
        self.calls.append(("freeze_laser", laser_name, hold_s))

    def block_goal(self, goal_name: str) -> None:
        self.calls.append(("block_goal", goal_name))

    def fail_next_drive(self) -> None:
        self.calls.append(("fail_next_drive",))

    def raise_estop(self, hold_s: float) -> None:
        self.calls.append(("raise_estop", hold_s))

    def stall_telemetry(self, hold_s: float) -> None:
        self.calls.append(("stall_telemetry", hold_s))

    def step_back_clock(self, step_ms: int) -> None:
        self.calls.append(("step_back_clock", step_ms))


class RecordingArnet(ArnetFaultTarget):
    """Its own class: delay_output is also a method of the ARCL target."""

    def __init__(self, calls: list[tuple[object, ...]]) -> None:
        self._calls = calls

    def repeat_scan_reply(self, laser_name: str, count: int) -> None:
        self._calls.append(("repeat_scan_reply", laser_name, count))

    def delay_output(self, delay_ms: int, duration_s: float) -> None:
        self._calls.append(("delay_arnet_output", delay_ms, duration_s))


def _targets(ports: RecordingPorts) -> FaultTargets:
    return FaultTargets(ports, ports, ports, ports, RecordingArnet(ports.calls))


def _runner(
    faults: list[ScheduledFault],
    ports: RecordingPorts,
    lines: tuple[str, ...] = ("A", "B"),
    within_s: float = 10,
) -> tuple[ScenarioRunner, ArclLinesInOrderEvaluator]:
    evaluator = ArclLinesInOrderEvaluator(
        "check-0", ArclLinesInOrderCheck(type="arcl_lines_in_order", lines=lines, within_s=within_s)
    )
    return ScenarioRunner("demo", faults, _targets(ports), [evaluator]), evaluator


def _fault(at_s: float, body: FaultBody) -> ScheduledFault:
    return ScheduledFault(at_s=at_s, body=body)


@pytest.mark.parametrize(
    ("body", "expected_call"),
    [
        (DropConnectionFault(type="drop_connection"), ("drop_connection",)),
        (
            DelayOutputFault(type="delay_output", delay_ms=250, duration_s=4),
            ("delay_output", 250, 4),
        ),
        (DropNextLinesFault(type="drop_next_lines", count=3), ("drop_next_lines", 3)),
        (ReorderNextLinesFault(type="reorder_next_lines", count=2), ("reorder_next_lines", 2)),
        (
            ForceLocalizationScoreFault(type="force_localization_score", score=0.2, hold_s=3),
            ("force_localization_score", 0.2, 3),
        ),
        (
            BlindLaserFault(type="blind_laser", laser_name="front", hold_s=2),
            ("blind_laser", "front", 2),
        ),
        (BlockGoalFault(type="block_goal", goal_name="Stage"), ("block_goal", "Stage")),
        (FailNextDriveFault(type="fail_next_drive"), ("fail_next_drive",)),
        (RaiseEstopFault(type="raise_estop", hold_s=5), ("raise_estop", 5)),
        (StallTelemetryFault(type="stall_telemetry", hold_s=12), ("stall_telemetry", 12)),
        (StepBackClockFault(type="step_back_clock", step_ms=500), ("step_back_clock", 500)),
        (
            FreezeLaserFault(type="freeze_laser", laser_name="front", hold_s=2),
            ("freeze_laser", "front", 2),
        ),
        (
            RepeatScanReplyFault(type="repeat_scan_reply", laser_name="front", count=1),
            ("repeat_scan_reply", "front", 1),
        ),
        (
            DelayArnetOutputFault(type="delay_arnet_output", delay_ms=900, duration_s=1),
            ("delay_arnet_output", 900, 1),
        ),
    ],
)
def test_fault_routes_to_port_method(body: FaultBody, expected_call: tuple[object, ...]) -> None:
    ports = RecordingPorts()
    runner, _ = _runner([_fault(1, body)], ports)

    runner.apply_due_faults(1 * US)

    assert ports.calls == [expected_call]


def test_mqtt_fault_without_mqtt_is_skipped_and_logged(caplog: pytest.LogCaptureFixture) -> None:
    # A scenario with MQTT faults must still run without --mqtt-url, so ARCL checks stay usable.
    ports = RecordingPorts()
    evaluator = ArclLinesInOrderEvaluator(
        "check-0", ArclLinesInOrderCheck(type="arcl_lines_in_order", lines=("A",), within_s=10)
    )
    stall = _fault(1, StallTelemetryFault(type="stall_telemetry", hold_s=12))
    runner = ScenarioRunner("demo", [stall], FaultTargets(ports, ports, ports), [evaluator])

    runner.apply_due_faults(1 * US)

    assert ports.calls == []
    assert "needs --mqtt-url" in caplog.text


@pytest.mark.parametrize(
    "body",
    [
        RepeatScanReplyFault(type="repeat_scan_reply", laser_name="front", count=1),
        DelayArnetOutputFault(type="delay_arnet_output", delay_ms=900, duration_s=1),
    ],
)
def test_arnet_fault_without_arnet_is_skipped_and_logged(
    body: FaultBody, caplog: pytest.LogCaptureFixture
) -> None:
    # A scenario with scan transport faults must still run without --arnet-port.
    ports = RecordingPorts()
    evaluator = ArclLinesInOrderEvaluator(
        "check-0", ArclLinesInOrderCheck(type="arcl_lines_in_order", lines=("A",), within_s=10)
    )
    targets = FaultTargets(ports, ports, ports)
    runner = ScenarioRunner("demo", [_fault(1, body)], targets, [evaluator])

    runner.apply_due_faults(1 * US)

    assert ports.calls == []
    assert "needs --arnet-port" in caplog.text


def test_faults_apply_once_in_time_order_and_only_when_due() -> None:
    ports = RecordingPorts()
    late = _fault(5, BlockGoalFault(type="block_goal", goal_name="Late"))
    early = _fault(2, FailNextDriveFault(type="fail_next_drive"))
    runner, _ = _runner([late, early], ports)

    runner.apply_due_faults(1 * US)
    assert ports.calls == []

    runner.apply_due_faults(6 * US)
    runner.apply_due_faults(7 * US)

    assert ports.calls == [("fail_next_drive",), ("block_goal", "Late")]
    assert [applied.applied_at_us for applied in runner.applied_faults()] == [6 * US, 6 * US]


def test_lines_in_order_pass_with_noise_between() -> None:
    runner, evaluator = _runner([], RecordingPorts())

    for stamp_us, line in [(1 * US, "A"), (2 * US, "noise"), (3 * US, "B")]:
        evaluator.on_line_sent(stamp_us, SESSION, line)

    assert runner.is_finished(3 * US)
    result = runner.result()
    assert result.outcomes[0].is_passed
    assert result.outcomes[0].decided_at_us == 3 * US
    assert result.exit_code() == 0


def test_missing_line_fails_after_deadline_with_reason() -> None:
    runner, evaluator = _runner([], RecordingPorts())
    evaluator.on_line_sent(1 * US, SESSION, "A")

    assert not runner.is_finished(10 * US)
    assert runner.is_finished(10 * US + 1)

    outcome = runner.result().outcomes[0]
    assert not outcome.is_passed
    assert "'B'" in outcome.reason
    assert outcome.decided_at_us == 10 * US + 1
    assert runner.result().exit_code() == 1


def test_late_line_does_not_count() -> None:
    runner, evaluator = _runner([], RecordingPorts(), lines=("A",))

    evaluator.on_line_sent(10 * US + 1, SESSION, "A")

    assert runner.is_finished(11 * US)
    assert not runner.result().outcomes[0].is_passed


def test_out_of_order_lines_fail() -> None:
    runner, evaluator = _runner([], RecordingPorts())

    evaluator.on_line_sent(1 * US, SESSION, "B")
    evaluator.on_line_sent(2 * US, SESSION, "A")

    assert runner.is_finished(11 * US)
    outcome = runner.result().outcomes[0]
    assert not outcome.is_passed
    assert "'B'" in outcome.reason


def test_reordered_wire_from_arcl_fault_fails() -> None:
    ports = RecordingPorts()
    reorder = _fault(1, ReorderNextLinesFault(type="reorder_next_lines", count=2))
    runner, evaluator = _runner([reorder], ports)

    runner.apply_due_faults(1 * US)
    # The ARCL server now sends the pair reversed; the evaluator sees only the wire.
    evaluator.on_line_sent(2 * US, SESSION, "B")
    evaluator.on_line_sent(2 * US, SESSION, "A")

    assert ports.calls == [("reorder_next_lines", 2)]
    assert runner.is_finished(11 * US)
    assert runner.result().exit_code() == 1


def test_prefix_of_expected_line_does_not_match() -> None:
    runner, evaluator = _runner([], RecordingPorts(), lines=("Going to Stage",))

    evaluator.on_line_sent(1 * US, SESSION, "Going to Stage 2")

    assert runner.is_finished(11 * US)
    assert not runner.result().outcomes[0].is_passed


def test_run_with_no_checks_never_finishes_by_itself() -> None:
    # Nothing decides the run, so only a stop ends it (Ctrl+C, SIGTERM, POST /stop).
    runner = ScenarioRunner("empty", [], _targets(RecordingPorts()), [])

    assert not runner.is_finished(0)
    assert not runner.is_finished(1000 * US)
    assert runner.result().exit_code() == 0


def test_injected_fault_waits_for_next_apply_and_is_recorded() -> None:
    ports = RecordingPorts()
    runner, _ = _runner([], ports)

    runner.inject_fault(DropConnectionFault(type="drop_connection"))

    assert ports.calls == []
    runner.apply_due_faults(2 * US)
    assert ports.calls == [("drop_connection",)]
    assert runner.applied_faults()[0].applied_at_us == 2 * US


def test_injected_faults_apply_in_injection_order() -> None:
    ports = RecordingPorts()
    runner, _ = _runner([], ports)

    runner.inject_fault(DropNextLinesFault(type="drop_next_lines", count=1))
    runner.inject_fault(FailNextDriveFault(type="fail_next_drive"))
    runner.apply_due_faults(US)

    assert ports.calls == [("drop_next_lines", 1), ("fail_next_drive",)]


def test_a_reported_failure_fails_a_run_with_no_checks_and_does_not_end_it() -> None:
    # A rule that no scenario check covers (the robot touched a person) must reach the
    # exit code. The run goes on, so the tester sees what the robot does next.
    runner = ScenarioRunner("empty", [], _targets(RecordingPorts()), [])

    runner.report_failure("no_contact", "the robot touched person p at tick 7", 7 * US)

    assert not runner.is_finished(8 * US)
    (outcome,) = runner.result().outcomes
    assert (outcome.check_name, outcome.is_passed) == ("no_contact", False)
    assert (outcome.reason, outcome.decided_at_us) == (
        "the robot touched person p at tick 7",
        7 * US,
    )
    assert runner.result().exit_code() == 1


def test_a_reported_failure_fails_a_run_whose_checks_pass() -> None:
    runner, evaluator = _runner([], RecordingPorts())

    runner.report_failure("no_contact", "contact", 1 * US)
    # The scenario check is still open, so the report alone must not finish the run.
    assert not runner.is_finished(1 * US)
    for stamp_us, line in [(2 * US, "A"), (3 * US, "B")]:
        evaluator.on_line_sent(stamp_us, SESSION, line)

    assert runner.is_finished(3 * US)
    result = runner.result()
    assert [outcome.is_passed for outcome in result.outcomes] == [True, False]
    assert result.exit_code() == 1


def test_only_the_first_report_of_a_failure_counts() -> None:
    # The result must name the first cause, not the last of many.
    runner = ScenarioRunner("empty", [], _targets(RecordingPorts()), [])

    runner.report_failure("no_contact", "first", 1 * US)
    runner.report_failure("no_contact", "second", 2 * US)

    (outcome,) = runner.result().outcomes
    assert (outcome.reason, outcome.decided_at_us) == ("first", 1 * US)
