from nuuops_sim.config.value_source import ValueSource


def check_value_matches_source(
    value: float | None, source: ValueSource, parameter: str | None
) -> None:
    # A known source with no number, or a number with source unknown, hides a gap.
    if source is ValueSource.UNKNOWN and value is not None:
        msg = "source 'unknown' needs value null"
        raise ValueError(msg)
    if source is not ValueSource.UNKNOWN and value is None:
        msg = f"source '{source}' needs a value, got null"
        raise ValueError(msg)
    # The parameter names the map line the value came from, so only source map has one.
    if source is ValueSource.MAP and parameter is None:
        msg = "source 'map' needs a parameter such as 'Path Planning Settings/MaxSpeed'"
        raise ValueError(msg)
    if source is not ValueSource.MAP and parameter is not None:
        msg = f"source '{source}' must not name a map parameter"
        raise ValueError(msg)
