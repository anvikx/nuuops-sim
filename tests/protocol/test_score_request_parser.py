import pytest

from nuuops_sim.protocol.score_request_parser import ScoreRequestParser


@pytest.mark.parametrize(
    ("payload", "period_s"),
    [
        (b'{"interval":"1s"}', 1.0),
        (b'{"interval":"500ms"}', 0.5),
        (b'{"interval":"0.25s"}', 0.25),
        (b'{"interval":"100ms"}', 0.1),
    ],
)
def test_interval_gives_the_period(payload: bytes, period_s: float) -> None:
    assert ScoreRequestParser().period_s(payload) == pytest.approx(period_s)


@pytest.mark.parametrize(
    "payload",
    [
        b"not json",
        b"[]",
        b"{}",
        b'{"interval":1}',
        b'{"interval":"1min"}',
        b'{"interval":"0s"}',
        b'{"interval":"-1s"}',
        b'{"interval":" 1s"}',
        b'{"interval":"' + b"9" * 400 + b's"}',
        b"[" * 100_000,
        # Below the floor, the score would go out on every tick.
        b'{"interval":"0.0001ms"}',
        b'{"interval":"50ms"}',
        # Arabic-Indic one: only ASCII digits are an interval.
        '{"interval":"\u0661s"}'.encode(),
    ],
)
def test_payload_without_a_valid_interval_gives_none(payload: bytes) -> None:
    assert ScoreRequestParser().period_s(payload) is None
