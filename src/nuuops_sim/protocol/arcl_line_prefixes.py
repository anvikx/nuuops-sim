"""Fixed wording of ARCL lines. NuuOps matches these prefixes, so a change breaks its client.

Source of truth is the vault file arcl_commands.md (real robot behaviour). NuuOps sources are
cited only where the vault is silent.
"""

from nuuops_sim.model.charge_state import ChargeState
from nuuops_sim.model.docking_state import DockingState
from nuuops_sim.model.forced_docking_state import ForcedDockingState

# NuuOps ArclConnection.java:168-187 and ArclMessageClassifier.java:17-51.
GOING_TO = "Going to"
GOING_TO_POINT = "Going to point"
ARRIVED_AT = "Arrived at"
ARRIVED_AT_POINT = "Arrived at point"
FAILED_GOING_TO_GOAL = "Failed going to goal"
# Vault arcl_commands.md, Error subtypes: the push carries this prefix, the Status text does not.
ERROR = "Error:"
# Vault arcl_commands.md:303 (tested): the robot answers an unreachable gotoPoint with this line.
# It sends the same line for every point failure, the vault has no other tested wording.
CANNOT_FIND_PATH = "Cannot find path"
INTERRUPTED = "Interrupted:"
STOPPING = "Stopping"
STOPPED = "Stopped"
PATROLLING_ROUTE = "Patrolling route"
# vault arcl_commands.md:252. A one lap patrol adds this word after the route name.
ONCE_SUFFIX = "once"
DRIVING_TO = "Driving to"  # vault arcl_commands.md:545 (manual status example)
FINISHED_PATROLLING_ROUTE = "Finished patrolling route"
# Omron expert, robot replies to doTask, 2026-11-11.
WILL_DO_TASK = "Will do task"
DOING_TASK = "Doing task"
COMPLETED_DOING_TASK = "Completed doing task"
# Assumed: no robot reply for a failed task is logged. Same pattern as the other two.
FAILED_DOING_TASK = "Failed doing task"

# NuuOps ArclResponseParser.java:254-257.
DOCKING_STATE = "DockingState:"
FORCED_STATE = "ForcedState:"
CHARGE_STATE = "ChargeState:"

# vault arcl_commands.md:728 (queryDockStatus). ChargeState words: Not, Bulk, Overcharge, Float.
# model.ChargeState.CHARGING and model.ForcedDockingState.NONE have no word on the real robot.
DOCKING_STATE_WORDS = {
    DockingState.DOCKING: "Docking",
    DockingState.DOCKED: "Docked",
    DockingState.UNDOCKED: "Undocked",
    DockingState.UNDOCKING: "Undocking",
}
FORCED_STATE_WORDS = {
    ForcedDockingState.FORCED: "Forced",
    ForcedDockingState.UNFORCED: "Unforced",
}
CHARGE_STATE_WORDS = {
    ChargeState.NOT_CHARGING: "Not",
    ChargeState.BULK: "Bulk",
    ChargeState.OVERCHARGE: "Overcharge",
    ChargeState.FLOAT: "Float",
}

# NuuOps ArclResponseParser.java:123-142 (queryMotors reply). Vault arcl_commands.md:746-753.
# The user deferred the EStop wording, so the queryMotors lines below are unconfirmed.
MOTORS_ENABLED = "Motors enabled"
E_STOP_PRESSED = "EStop pressed"
E_STOP_RELIEVED = "EStop relieved but motors still disabled"

# Vault arcl_commands.md:770-780 (faultsGet). NuuOps ArclResponseParser.java:150-158 needs all
# seven fields. The vault leaves <type> open, so the type word is unconfirmed.
FAULT_ENTRY = "FaultList:"
FAULT_TYPE_APPLICATION = "Fault_Application"
END_OF_FAULT_LIST = "End of FaultList"

# NuuOps ArclResponseParser.java:34-38 (oneLineStatus) and :186-193 (mapObjectInfo).
# Vault arcl_commands.md:579-599 and :1556-1582 (both tested).
BATTERY_STATE_OF_CHARGE = "StateOfCharge:"
MAP_OBJECT_INFO_ENTRY = "MapObjectInfo:"
MAP_OBJECT_COORDINATES = "MapObjectInfoCoord:"
MAP_OBJECT_TYPE_GOAL = "Goal"
END_OF_MAP_OBJECT_INFO = "End of MapObjectInfo"
RANGE_DEVICE_CURRENT = "RangeDeviceGetCurrent:"

# NuuOps ArclResponseParser.java:86-110 and ArclCommand.java:55-56.
GOAL_ENTRY = "Goal:"
ROUTE_ENTRY = "Route:"
END_OF_GOALS = "End of goals"
END_OF_ROUTES = "End of routes"
ROUTES_HEADER = "Routes"  # vault arcl_commands.md:629, first line of the getRoutes reply

# vault arcl_commands.md:53 (manual 4.1): the reply to a mistyped command is exactly this.
UNKNOWN_COMMAND = "Unknown command"
# NuuOps ArclConnectionTest.java:207. The vault does not document the reply to a bad argument.
COMMAND_ERROR_DESCRIPTION = "CommandErrorDescription:"
# Omron expert, robot reply to doTask with an unknown task, 2026-11-11. The line before
# CommandErrorDescription echoes the command.
COMMAND_ERROR = "CommandError:"

# vault arcl_commands.md:561-568 (status reply, tested). Lines come in this order.
EXTENDED_STATUS = "ExtendedStatusForHumans:"
STATUS = "Status:"
STATE_OF_CHARGE = "StateOfCharge:"
LOCATION = "Location:"
LOCALIZATION_SCORE = "LocalizationScore:"
TEMPERATURE = "Temperature:"
# vault arcl_commands.md:599 and RobotTelemetry: sent when the robot has no sensor reading.
NO_TEMPERATURE_READING = -127

# NuuOps ArclConnection.java:121-148. It reads one prompt line, sends the password, then reads
# lines until one contains END_OF_COMMANDS. A line with "wrong" or "denied" fails the login.
LINE_ENDING = "\r\n"
PASSWORD_PROMPT = "Enter password:"  # noqa: S105 (wire text)
WELCOME = "Welcome to the NuuOps Sim ARCL server"
COMMAND_LIST_ENTRY = "Command:"
END_OF_COMMANDS = "End of commands"
WRONG_PASSWORD = "Wrong password"  # noqa: S105 (wire text)
