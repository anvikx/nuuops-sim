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
QUERY_MOTORS = "querymotors"
GET_FAULTS = "faultsget"
ONE_LINE_STATUS = "onelinestatus"
MAP_OBJECT_INFO = "mapobjectinfo"

ALL = (
    GOTO,
    GOTO_POINT,
    PATROL,
    PATROL_ONCE,
    STOP,
    DOCK,
    STATUS,
    GET_GOALS,
    GET_ROUTES,
    QUERY_MOTORS,
    GET_FAULTS,
    ONE_LINE_STATUS,
    MAP_OBJECT_INFO,
)
