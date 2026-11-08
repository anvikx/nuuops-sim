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
INTERRUPTED = "Interrupted:"
STOPPING = "Stopping"
STOPPED = "Stopped"
PATROLLING_ROUTE = "Patrolling route"
# vault arcl_commands.md:243. A one lap patrol adds this word after the route name.
ONCE_SUFFIX = "once"
DRIVING_TO = "Driving to"  # vault arcl_commands.md:536 (manual status example)
FINISHED_PATROLLING_ROUTE = "Finished patrolling route"

# NuuOps ArclResponseParser.java:254-257.
DOCKING_STATE = "DockingState:"
FORCED_STATE = "ForcedState:"
CHARGE_STATE = "ChargeState:"

# vault arcl_commands.md:719 (queryDockStatus). ChargeState words: Not, Bulk, Overcharge, Float.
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

# NuuOps ArclResponseParser.java:123-142 (queryMotors reply).
E_STOP_PRESSED = "EStop pressed"
E_STOP_RELIEVED = "EStop relieved but motors still disabled"

# NuuOps ArclResponseParser.java:86-110 and ArclCommand.java:55-56.
GOAL_ENTRY = "Goal:"
ROUTE_ENTRY = "Route:"
END_OF_GOALS = "End of goals"
END_OF_ROUTES = "End of routes"
ROUTES_HEADER = "Routes"  # vault arcl_commands.md:620, first line of the getRoutes reply

# vault arcl_commands.md:53 (manual 4.1): the reply to a mistyped command is exactly this.
UNKNOWN_COMMAND = "Unknown command"
# NuuOps ArclConnectionTest.java:207. The vault does not document the reply to a bad argument.
COMMAND_ERROR_DESCRIPTION = "CommandErrorDescription:"

# vault arcl_commands.md:552-559 (status reply, tested). Lines come in this order.
EXTENDED_STATUS = "ExtendedStatusForHumans:"
STATUS = "Status:"
STATE_OF_CHARGE = "StateOfCharge:"
LOCATION = "Location:"
LOCALIZATION_SCORE = "LocalizationScore:"
TEMPERATURE = "Temperature:"
# vault arcl_commands.md:590 and RobotTelemetry: sent when the robot has no sensor reading.
NO_TEMPERATURE_READING = -127

# NuuOps ArclConnection.java:121-148. It reads one prompt line, sends the password, then reads
# lines until one contains END_OF_COMMANDS. A line with "wrong" or "denied" fails the login.
LINE_ENDING = "\r\n"
PASSWORD_PROMPT = "Enter password:"  # noqa: S105 (wire text)
WELCOME = "Welcome to the NuuOps Sim ARCL server"
COMMAND_LIST_ENTRY = "Command:"
END_OF_COMMANDS = "End of commands"
WRONG_PASSWORD = "Wrong password"  # noqa: S105 (wire text)
