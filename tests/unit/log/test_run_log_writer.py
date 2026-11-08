import json

import pytest

from nuuops_sim.log import RunLogWriter

HEADER = {"seed": 7, "scenario_hash": "abc", "profile_hash": "def"}


def lines(path):
    return path.read_text(encoding="utf-8").splitlines()


def test_header_first_and_file_grows_per_write(tmp_path):
    path = tmp_path / "run.jsonl"
    with RunLogWriter(path) as writer:
        writer.open(HEADER)
        assert json.loads(lines(path)[0]) == {"type": "header", **HEADER}
        for count in range(1, 4):
            writer.write("pose", count * 100_000, {"x": count})
            assert len(lines(path)) == count + 1
    records = [json.loads(line) for line in lines(path)]
    assert records[-1] == {"type": "pose", "stamp_us": 300_000, "payload": {"x": 3}}


def test_write_after_close_raises(tmp_path):
    writer = RunLogWriter(tmp_path / "run.jsonl")
    writer.open(HEADER)
    writer.close()
    with pytest.raises(RuntimeError, match="closed"):
        writer.write("pose", 0, {})


def test_write_before_open_and_reopen_raise(tmp_path):
    writer = RunLogWriter(tmp_path / "run.jsonl")
    with pytest.raises(RuntimeError, match="not open"):
        writer.write("pose", 0, {})
    writer.open(HEADER)
    with pytest.raises(RuntimeError, match="already"):
        writer.open(HEADER)
    writer.close()
