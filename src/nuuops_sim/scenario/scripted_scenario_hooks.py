from nuuops_sim.scenario.scenario_runner import ScenarioRunner
from nuuops_sim.scenario.scripted_command_player import ScriptedCommandPlayer


class ScriptedScenarioHooks:
    """ScenarioRunner plus scripted commands, in the shape the tick loop asks for.

    Commands play before the faults of the same tick: the command inbox drains right after,
    so a command at the same time as a fault still runs before the fault changes the robot.
    """

    def __init__(self, runner: ScenarioRunner, player: ScriptedCommandPlayer) -> None:
        self._runner = runner
        self._player = player

    def apply_due_faults(self, now_us: int) -> None:
        self._player.play_due(now_us)
        self._runner.apply_due_faults(now_us)

    def evaluate_checks(self, now_us: int) -> None:
        self._runner.evaluate_checks(now_us)

    def is_finished(self, now_us: int) -> bool:
        return self._runner.is_finished(now_us)
