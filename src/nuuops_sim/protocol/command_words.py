"""Lower case ARCL command words. Matching is case insensitive, so the parser lower-cases first."""

GOTO = "goto"
GOTO_POINT = "gotopoint"
PATROL = "patrol"
PATROL_ONCE = "patrolonce"
STOP = "stop"
DOCK = "dock"
STATUS = "status"
GET_GOALS = "getgoals"
GET_ROUTES = "getroutes"

ALL = (GOTO, GOTO_POINT, PATROL, PATROL_ONCE, STOP, DOCK, STATUS, GET_GOALS, GET_ROUTES)
