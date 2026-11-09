from pathlib import Path

from nuuops_sim.log import RunLogReader, RunLogWriter


def _written_log(path: Path, tick_count: int) -> RunLogWriter:
    writer = RunLogWriter(path)
    writer.open({"scenario": "demo"})
    for tick in range(tick_count):
        writer.write("tick", tick, {"tick_count": tick})
    return writer


def test_reads_only_records_after_the_given_line(tmp_path: Path) -> None:
    writer = _written_log(tmp_path / "run.jsonl", 3)

    records, next_after_line = RunLogReader(writer.path).read_after(2, 10)

    assert [record["stamp_us"] for record in records] == [1, 2]
    assert next_after_line == 4


def test_page_is_bounded_and_next_line_continues_it(tmp_path: Path) -> None:
    writer = _written_log(tmp_path / "run.jsonl", 5)
    reader = RunLogReader(writer.path)

    first, cursor = reader.read_after(0, 3)
    second, _ = reader.read_after(cursor, 3)

    assert [record["type"] for record in first] == ["header", "tick", "tick"]
    assert [record["stamp_us"] for record in second] == [2, 3, 4]


def test_nothing_new_returns_the_same_cursor(tmp_path: Path) -> None:
    writer = _written_log(tmp_path / "run.jsonl", 1)

    assert RunLogReader(writer.path).read_after(2, 10) == ([], 2)


def test_reads_a_log_that_is_still_open(tmp_path: Path) -> None:
    writer = _written_log(tmp_path / "run.jsonl", 1)
    reader = RunLogReader(writer.path)
    reader.read_after(0, 10)

    writer.write("tick", 9, {})

    assert reader.read_after(2, 10)[0][0]["stamp_us"] == 9
