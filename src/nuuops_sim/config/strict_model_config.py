from pydantic import ConfigDict

# A typo in a YAML key must fail the load, not be dropped. Frozen so no layer edits a profile.
# json.loads reads Infinity, and gt=0 lets it pass. An infinite size or pose breaks the world.
STRICT_MODEL_CONFIG = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
