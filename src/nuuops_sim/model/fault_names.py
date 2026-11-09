import re

# One name per fault kind. faultsGet prints a name as a bare token and again inside double
# quotes, and NuuOps reads it with \S+ (ArclResponseParser.java:150-158), so a name holds
# no whitespace and no double quote.
LOCALIZATION_FORCED = "LocalizationForced"
LASER_BLIND = "LaserBlind"
GOAL_BLOCKED = "GoalBlocked"
DRIVE_FAILURE_PENDING = "DriveFailurePending"
E_STOP = "EStop"

_UNSAFE_CHARACTERS = re.compile(r'[\s"]')
_REPLACEMENT = "_"


def fault_name_for(kind: str, subject: str) -> str:
    """Names one fault of a kind on a subject, for example LaserBlind:Front Laser."""
    return f"{kind}:{_UNSAFE_CHARACTERS.sub(_REPLACEMENT, subject)}"
