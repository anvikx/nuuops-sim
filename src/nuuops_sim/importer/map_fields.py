import shlex

from nuuops_sim.importer.map_format_error import MapFormatError

NumberedLine = tuple[int, str]


def split_fields(text: str, line_number: int) -> list[str]:
    """Splits on spaces but keeps a quoted goal name such as "Lab Entrance" in one field."""
    try:
        return shlex.split(text)
    except ValueError as error:
        raise MapFormatError(line_number, f"bad quoting: {error}") from error


def to_float(text: str, line_number: int) -> float:
    try:
        return float(text)
    except ValueError as error:
        raise MapFormatError(line_number, f"expected a number, got {text!r}") from error


def to_int(text: str, line_number: int) -> int:
    try:
        return int(text)
    except ValueError as error:
        raise MapFormatError(line_number, f"expected an integer, got {text!r}") from error
