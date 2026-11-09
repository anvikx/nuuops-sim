import json
from itertools import islice
from pathlib import Path


class RunLogReader:
    """Reads records back from a run log file that RunLogWriter is still appending to.

    Every write is one whole line followed by a flush on the same thread, so a read never
    sees half a record. ponytail: each page scans the file from the top, so a very long run
    costs O(file) per call. Add a line offset index if that shows up.
    """

    def __init__(self, path: Path) -> None:
        self._path = path

    def read_after(self, after_line: int, max_records: int) -> tuple[list[dict[str, object]], int]:
        """Return up to max_records records after line after_line (1 based) and the last line
        number returned, or after_line when nothing is new.
        """
        with self._path.open(encoding="utf-8") as lines:
            page = list(islice(lines, after_line, after_line + max_records))
        return [json.loads(line) for line in page], after_line + len(page)
