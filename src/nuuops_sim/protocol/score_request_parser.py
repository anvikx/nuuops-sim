import json
import re

# The interval format is assumed from the one request NuuOps sends: {"interval":"1s"}.
# [0-9], not \d: \d also matches non-ASCII digits.
_INTERVAL_PATTERN = re.compile(r"([0-9]+(?:\.[0-9]+)?)(ms|s)")
_SECONDS_PER_UNIT = {"ms": 0.001, "s": 1.0}
# Any client with the broker login can publish here. The real request is 17 bytes. The bound
# keeps a deeply nested payload from raising RecursionError in json.loads on the tick, and
# keeps the number too short to overflow to inf.
MAX_REQUEST_BYTES = 256
# Assumed floor: one tick of the default 0.1 s step. A shorter period would let any client
# with the login make the sim publish the score on every tick.
MIN_PERIOD_S = 0.1


class ScoreRequestParser:
    """Reads the publish period out of a localization score request payload."""

    def period_s(self, payload: bytes) -> float | None:
        """Return the requested period, or None when the payload holds no valid interval."""
        interval = self._interval_text(payload)
        if interval is None:
            return None

        match = _INTERVAL_PATTERN.fullmatch(interval)
        if match is None:
            return None
        period_s = float(match[1]) * _SECONDS_PER_UNIT[match[2]]
        return period_s if period_s >= MIN_PERIOD_S else None

    def _interval_text(self, payload: bytes) -> str | None:
        if len(payload) > MAX_REQUEST_BYTES:
            return None
        try:
            request = json.loads(payload)
        except ValueError:
            return None
        interval = request.get("interval") if isinstance(request, dict) else None
        return interval if isinstance(interval, str) else None
