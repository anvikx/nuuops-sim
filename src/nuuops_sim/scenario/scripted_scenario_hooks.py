from nuuops_sim.scenario.obstacle_scheduler import ObstacleScheduler
from nuuops_sim.scenario.scenario_runner import ScenarioRunner
from nuuops_sim.scenario.scripted_command_player import ScriptedCommandPlayer


class ScriptedScenarioHooks:
    """ScenarioRunner, scripted commands and scheduled obstacles, in the shape the tick loop
    asks for.

    Commands play before the faults of the same tick: the command inbox drains right after,
    so a command at the same time as a fault still runs before the fault changes the robot.
    Obstacles come in at the tick start too, so the robot sees them in the sensor step of
    the same tick.
    """

    def __init__(
        self,
        runner: ScenarioRunner,
        player: ScriptedCommandPlayer,
        obstacles: ObstacleScheduler,
    ) -> None:
        self._runner = runner
        self._player = player
        self._obstacles = obstacles

    def apply_due_faults(self, now_us: int) -> None:
        self._player.play_due(now_us)
        self._runner.apply_due_faults(now_us)
        self._obstacles.apply_due(now_us)

    def evaluate_checks(self, now_us: int) -> None:
        self._runner.evaluate_checks(now_us)

    def is_finished(self, now_us: int) -> bool:
        return self._runner.is_finished(now_us)
