"""Lower case ARCL command words. Matching is case insensitive, so the parser lower-cases first."""

GOTO = "goto"
GOTO_POINT = "gotopoint"
PATROL = "patrol"
PATROL_ONCE = "patrolonce"
STOP = "stop"
DOCK = "dock"
UNDOCK = "undock"
STATUS = "status"
GET_GOALS = "getgoals"
GET_ROUTES = "getroutes"
QUERY_MOTORS = "querymotors"
QUERY_DOCK_STATUS = "querydockstatus"
GET_FAULTS = "faultsget"
ONE_LINE_STATUS = "onelinestatus"
MAP_OBJECT_INFO = "mapobjectinfo"
DO_TASK = "dotask"
RANGE_DEVICE_GET_CURRENT = "rangedevicegetcurrent"

# doTask task names, from the robot task list. Matching is case insensitive, as for commands.
TASK_MOVE = "move"
TASK_SET_HEADING = "setheading"
TASK_DELTA_HEADING = "deltaheading"

ALL = (
    GOTO,
    GOTO_POINT,
    PATROL,
    PATROL_ONCE,
    STOP,
    DOCK,
    UNDOCK,
    STATUS,
    GET_GOALS,
    GET_ROUTES,
    QUERY_MOTORS,
    QUERY_DOCK_STATUS,
    GET_FAULTS,
    ONE_LINE_STATUS,
    MAP_OBJECT_INFO,
    DO_TASK,
    RANGE_DEVICE_GET_CURRENT,
)

# Read only queries. A client polls them many times a second, so they log at DEBUG.
QUERIES = (
    STATUS,
    GET_GOALS,
    GET_ROUTES,
    QUERY_MOTORS,
    QUERY_DOCK_STATUS,
    GET_FAULTS,
    ONE_LINE_STATUS,
    MAP_OBJECT_INFO,
    RANGE_DEVICE_GET_CURRENT,
)
