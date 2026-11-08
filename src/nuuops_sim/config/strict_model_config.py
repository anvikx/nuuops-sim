from pydantic import ConfigDict

# A typo in a YAML key must fail the load, not be dropped. Frozen so no layer edits a profile.
STRICT_MODEL_CONFIG = ConfigDict(frozen=True, extra="forbid")
