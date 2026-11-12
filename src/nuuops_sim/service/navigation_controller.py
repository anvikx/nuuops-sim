from collections.abc import Callable

from nuuops_sim.event import (
    Arrived,
    ArrivedAtPoint,
    EStopChanged,
    FailedGoingTo,
    FailedGoingToPoint,
    GoingTo,
    GoingToPoint,
    Interrupted,
    InterruptibleActivity,
    NavigationEvent,
    NavigationEventListener,
    PatrolFinished,
    PatrolStarted,
    Stopped,
    Stopping,
    TaskAccepted,
    TaskCompleted,
    TaskFailed,
    TaskStarted,
)
from nuuops_sim.model import (
    EStopState,
    PatrolMode,
    Pose,
    RobotActivity,
    RobotTask,
    Twist,
    fault_names,
)
from nuuops_sim.port import BodyPort, NavigationFaultTarget, NavigationPort, SensorPort
from nuuops_sim.service.drive_phase import DrivePhase
from nuuops_sim.service.drive_run import DriveRun
from nuuops_sim.service.heading_aligner import HeadingAligner
from nuuops_sim.service.navigation_planner import NavigationPlanner
from nuuops_sim.service.navigation_rules import NavigationRules
from nuuops_sim.service.no_path_error import NoPathError
from nuuops_sim.service.path_follower import PathFollower
from nuuops_sim.service.patrol_run import PatrolRun
from nuuops_sim.service.progress_timer import ProgressTimer
from nuuops_sim.service.task_driver import TaskDriver, TaskRun

US_PER_S = 1_000_000
# A float sum of ticks such as 0.1 ten times lands a hair off the hold time.
TIME_TOLERANCE_S = 1e-9

NO_PATH = "no path"
NO_PROGRESS = "no progress"
GOAL_OCCUPIED = "goal occupied"
GOAL_BLOCKED = "goal blocked by fault"
DRIVE_FAILED = "drive failed by fault"
E_STOP_PRESSED = "e-stop pressed"
TASK_BLOCKED = "blocked"

_MOVING_ACTIVITIES = frozenset(
    {
        RobotActivity.GOING_TO_GOAL,
        RobotActivity.GOING_TO_POINT,
        RobotActivity.PATROLLING,
        RobotActivity.DRIVING,
        RobotActivity.DOING_TASK,
    }
)


class NavigationController(NavigationPort, NavigationFaultTarget):
    """Goto, patrol, stop and the failure rules, run from the tick loop.

    Tick order: commands arrive in the inbox step, step() sets the drive command before the
    body moves, post_step() judges the result after the engine and the sensors moved. A
    command that fails at once still sends its start event first, as the real robot does
    (vault arcl_commands.md:303: "Going to point", then "Error: Cannot find path").
    """

    # Six collaborators, and the stamp source that is keyword only.
    def __init__(  # noqa: PLR0913
        self,
        planner: NavigationPlanner,
        follower: PathFollower,
        tasks: TaskDriver,
        body: BodyPort,
        sensors: SensorPort,
        rules: NavigationRules,
        *,
        stamp_us_source: Callable[[], int],
    ) -> None:
        self._planner = planner
        self._follower = follower
        self._tasks = tasks
        self._body = body
        self._sensors = sensors
        self._rules = rules
        self._stamp_us_source = stamp_us_source
        self._aligner = HeadingAligner(rules)
        self._listeners: list[NavigationEventListener] = []
        self._activity = RobotActivity.IDLE
        self._activity_target_name: str | None = None
        self._started: InterruptibleActivity | None = None
        self._run: DriveRun | None = None
        self._patrol: PatrolRun | None = None
        self._task: TaskRun | None = None
        self._last_drive_us = 0
        self._estop_remaining_s: float | None = None
        self._blocked_goal_names: set[str] = set()
        self._is_next_drive_failing = False
        self._dock_handler: Callable[[], None] | None = None
        self._undock_handler: Callable[[], None] | None = None

    @property
    def activity(self) -> RobotActivity:
        return self._activity

    @property
    def activity_target_name(self) -> str | None:
        return self._activity_target_name

    @property
    def planned_waypoints_mm(self) -> tuple[tuple[float, float], ...]:
        """The path of the current goto leg. Empty when no goto runs."""
        if self._run is None:
            return ()
        return self._run.path.waypoints_mm

    @property
    def e_stop_state(self) -> EStopState:
        return EStopState.PRESSED if self._is_estopped else EStopState.RELEASED

    def add_listener(self, listener: NavigationEventListener) -> None:
        self._listeners.append(listener)

    def go_to_goal(self, goal_name: str) -> None:
        goal = self._planner.goal(goal_name)
        self._begin(GoingTo(self._stamp_us(), goal_name), RobotActivity.GOING_TO_GOAL, goal_name)
        self._start_leg(goal.pose, goal_name)

    def go_to_point(self, target: Pose) -> None:
        self._begin(GoingToPoint(self._stamp_us(), target), RobotActivity.GOING_TO_POINT, None)
        self._start_leg(target, None)

    def patrol(self, route_name: str, mode: PatrolMode) -> None:
        route = self._planner.route(route_name)
        if not route.goal_names:
            msg = f"route {route_name!r} has no goals"
            raise ValueError(msg)
        # Fail before any event: a route that names a missing goal is a map error.
        for goal_name in route.goal_names:
            self._planner.goal(goal_name)
        self._begin(
            PatrolStarted(self._stamp_us(), route_name, mode),
            RobotActivity.PATROLLING,
            route_name,
        )
        self._patrol = PatrolRun(route, mode)
        self._start_next_leg()

    def do_task(self, task: RobotTask) -> None:
        # Will do task comes after the Interrupted line of the task it replaces.
        self._interrupt_current()
        self._emit(TaskAccepted(self._stamp_us(), task.label))
        self._begin(TaskStarted(self._stamp_us(), task.label), RobotActivity.DOING_TASK, task.label)
        refusal = self._refusal(None)
        if refusal is not None:
            self._fail_task(task.label, refusal)
            return

        self._task = self._tasks.start(task, self._pose())

    def set_dock_handler(self, handler: Callable[[], None]) -> None:
        """Docking is a sequence of states around a normal drive, so DockingController owns it."""
        self._dock_handler = handler

    def dock(self) -> None:
        if self._dock_handler is None:
            msg = "no dock handler set, build a DockingController"
            raise RuntimeError(msg)

        self._dock_handler()

    def set_undock_handler(self, handler: Callable[[], None]) -> None:
        self._undock_handler = handler

    def undock(self) -> None:
        if self._undock_handler is None:
            msg = "no undock handler set, build a DockingController"
            raise RuntimeError(msg)

        self._undock_handler()

    def drive_velocity(self, twist: Twist) -> None:
        if self._is_estopped:
            return

        self._interrupt_current()
        self._activity = RobotActivity.DRIVING
        self._activity_target_name = None
        self._last_drive_us = self._stamp_us()
        self._body.command_velocity(twist)

    def stop(self) -> None:
        self._halt()

    def cancel(self) -> None:
        # No goal queue exists yet, so cancel and stop drop the same things.
        self._halt()

    def block_goal(self, goal_name: str) -> None:
        self._planner.goal(goal_name)
        self._blocked_goal_names.add(goal_name)

    def fail_next_drive(self) -> None:
        self._is_next_drive_failing = True

    def active_fault_names(self) -> tuple[str, ...]:
        """Blocked goals stay active: nothing unblocks a goal in the sim."""
        names = [
            fault_names.fault_name_for(fault_names.GOAL_BLOCKED, name)
            for name in sorted(self._blocked_goal_names)
        ]
        if self._is_next_drive_failing:
            names.append(fault_names.DRIVE_FAILURE_PENDING)
        if self._is_estopped:
            names.append(fault_names.E_STOP)
        return tuple(names)

    def raise_estop(self, hold_s: float) -> None:
        if hold_s <= 0:
            msg = f"hold_s must be positive, got {hold_s}"
            raise ValueError(msg)
        if self._estop_remaining_s is not None:
            self._estop_remaining_s = max(self._estop_remaining_s, hold_s)
            return

        self._estop_remaining_s = hold_s
        self._emit(EStopChanged(self._stamp_us(), EStopState.PRESSED))
        self._interrupt_current()
        self._body.emergency_stop()
        if self._activity in _MOVING_ACTIVITIES:
            self._activity = RobotActivity.STOPPED

    def step(self, dt_s: float) -> None:
        """Tick step 5: count the E-stop hold, then set the drive command."""
        self._count_down_estop(dt_s)
        if self._is_estopped:
            return

        self._expire_ratio_drive()
        task = self._task
        if task is not None:
            self._body.command_velocity(task.twist(self._pose(), dt_s))
            return

        run = self._run
        if run is None:
            return

        pose = self._pose()
        if run.phase is DrivePhase.FOLLOWING:
            run.timer.advance(dt_s, run.remaining_mm(pose))
            self._reroute_if_blocked(run, pose, dt_s)
            speed_mm_s = self._body.odometry().twist.linear_mm_s
            self._body.command_velocity(self._follower.twist_toward(run.path, pose, speed_mm_s))
            return

        error_deg = self._aligner.error_deg(pose.heading_deg, run.target.heading_deg)
        self._body.command_velocity(self._aligner.twist_for(error_deg))

    def post_step(self) -> None:
        """Tick step 9: judge the new pose. Arrival, failure and the end of a stop."""
        if self._is_estopped:
            return

        self._finish_stop()
        task = self._task
        if task is not None:
            self._judge_task(task)
            return

        run = self._run
        if run is None:
            return

        pose = self._pose()
        if run.phase is DrivePhase.FOLLOWING:
            self._judge_following(run, pose)
            return

        self._judge_aligning(run, pose)

    @property
    def _is_estopped(self) -> bool:
        return self._estop_remaining_s is not None

    def _stamp_us(self) -> int:
        return self._stamp_us_source()

    def _pose(self) -> Pose:
        return self._sensors.localization().pose

    def _emit(self, event: NavigationEvent) -> None:
        for listener in self._listeners:
            listener.on_navigation_event(event)

    def _begin(
        self,
        started: InterruptibleActivity,
        activity: RobotActivity,
        target_name: str | None,
    ) -> None:
        self._interrupt_current()
        self._started = started
        self._activity = activity
        self._activity_target_name = target_name
        self._emit(started)

    def _interrupt_current(self) -> None:
        """Drop the running activity and say so. Nothing is said when none runs."""
        started = self._started
        self._started = None
        self._run = None
        self._patrol = None
        self._task = None
        if started is not None:
            self._emit(Interrupted(self._stamp_us(), started))

    def _halt(self) -> None:
        if self._activity not in _MOVING_ACTIVITIES:
            return

        self._interrupt_current()
        self._body.stop()
        self._activity = RobotActivity.STOPPING
        self._emit(Stopping(self._stamp_us()))

    def _finish_stop(self) -> None:
        if self._activity is not RobotActivity.STOPPING or not self._is_at_rest():
            return

        self._activity = RobotActivity.STOPPED
        self._emit(Stopped(self._stamp_us()))

    def _is_at_rest(self) -> bool:
        twist = self._body.odometry().twist
        return (
            abs(twist.linear_mm_s) <= self._rules.rest_linear_mm_s
            and abs(twist.angular_deg_s) <= self._rules.rest_angular_deg_s
        )

    def _count_down_estop(self, dt_s: float) -> None:
        if self._estop_remaining_s is None:
            return

        self._estop_remaining_s -= dt_s
        if self._estop_remaining_s > TIME_TOLERANCE_S:
            return

        self._estop_remaining_s = None
        self._emit(EStopChanged(self._stamp_us(), EStopState.RELEASED))

    def _expire_ratio_drive(self) -> None:
        if self._activity is not RobotActivity.DRIVING:
            return

        timeout_us = self._rules.drive_command_timeout_s * US_PER_S
        if self._stamp_us() - self._last_drive_us > timeout_us:
            self._activity = RobotActivity.IDLE

    def _refusal(self, goal_name: str | None) -> str | None:
        """Why a leg may not start: the E-stop, or a fault the scenario armed."""
        if self._is_estopped:
            return E_STOP_PRESSED
        if self._is_next_drive_failing:
            self._is_next_drive_failing = False
            return DRIVE_FAILED
        if goal_name in self._blocked_goal_names:
            return GOAL_BLOCKED
        return None

    def _start_leg(self, target: Pose, goal_name: str | None) -> None:
        refusal = self._refusal(goal_name)
        if refusal is not None:
            self._fail(target, goal_name, refusal)
            return

        try:
            path = self._planner.plan(self._pose(), target)
        except NoPathError:
            self._fail(target, goal_name, NO_PATH)
            return

        timer = ProgressTimer(self._rules.seconds_to_fail_s, self._rules.progress_margin_mm)
        self._run = DriveRun(target, goal_name, path, timer)

    def _start_next_leg(self) -> None:
        patrol = self._patrol
        if patrol is None:
            return

        goal_name = patrol.take_next_goal_name()
        if goal_name is None:
            self._finish_patrol(patrol)
            return

        self._start_leg(self._planner.goal(goal_name).pose, goal_name)

    def _finish_patrol(self, patrol: PatrolRun) -> None:
        self._started = None
        self._patrol = None
        self._activity = RobotActivity.ARRIVED
        self._emit(PatrolFinished(self._stamp_us(), patrol.route.name))

    def _fail(self, target: Pose, goal_name: str | None, reason: str) -> None:
        self._body.stop()
        self._started = None
        self._run = None
        self._patrol = None
        self._activity = RobotActivity.FAILED
        if goal_name is None:
            self._emit(FailedGoingToPoint(self._stamp_us(), target, reason))
            return

        self._emit(FailedGoingTo(self._stamp_us(), goal_name, reason))

    def _fail_task(self, label: str, reason: str) -> None:
        self._body.stop()
        self._started = None
        self._task = None
        self._activity = RobotActivity.TASK_FAILED
        self._emit(TaskFailed(self._stamp_us(), label, reason))

    def _judge_task(self, task: TaskRun) -> None:
        if task.has_failed:
            self._fail_task(task.label, TASK_BLOCKED)
            return

        if not task.is_done(self._pose()) or not self._is_at_rest():
            return

        self._body.stop()
        self._started = None
        self._task = None
        self._activity = RobotActivity.TASK_COMPLETED
        self._emit(TaskCompleted(self._stamp_us(), task.label))

    def _arrive(self, run: DriveRun) -> None:
        self._body.stop()
        self._run = None
        if self._patrol is not None:
            self._start_next_leg()
            return

        self._started = None
        self._activity = RobotActivity.ARRIVED
        if run.goal_name is None:
            self._emit(ArrivedAtPoint(self._stamp_us(), run.target))
            return

        self._emit(Arrived(self._stamp_us(), run.goal_name))

    def _judge_following(self, run: DriveRun, pose: Pose) -> None:
        if self._is_goal_occupied(run, pose):
            self._fail(run.target, run.goal_name, GOAL_OCCUPIED)
            return

        if pose.distance_to(run.target) <= self._rules.arrival_position_tolerance_mm:
            run.phase = DrivePhase.ALIGNING
            return

        if run.timer.has_expired:
            self._replan_or_fail(run, pose)

    def _is_goal_occupied(self, run: DriveRun, pose: Pose) -> bool:
        """The map rule: within the fail distance of a goal the lasers see occupied, give up."""
        if run.remaining_mm(pose) > self._rules.goal_occupied_fail_distance_mm:
            return False

        return self._planner.is_occupied(pose, run.target, self._rules.goal_occupied_radius_mm)

    def _replan_or_fail(self, run: DriveRun, pose: Pose) -> None:
        """Each expiry of the progress timer is one attempt. The last one fails the goal."""
        if run.replans_used >= self._rules.replan_attempt_limit:
            self._fail(run.target, run.goal_name, NO_PROGRESS)
            return

        run.replans_used += 1
        try:
            path = self._planner.replan(pose, run.target)
        except NoPathError:
            # Sealed by what the lasers see: keep the old path and wait for the next attempt.
            run.timer.restart(run.remaining_mm(pose))
            return

        run.replace_path(path, pose)

    def _reroute_if_blocked(self, run: DriveRun, pose: Pose, dt_s: float) -> None:
        """Plan around the laser hits when the path stays blocked for the reroute delay.

        A reroute uses no replan attempt and keeps the stalled time. SecsToFail and
        NumTimesToReplan still decide when a robot that stays blocked gives up.
        """
        if not self._follower.is_blocked(run.path, pose):
            run.blocked_s = 0.0
            return

        run.blocked_s += dt_s
        if run.blocked_s + TIME_TOLERANCE_S < self._rules.reroute_delay_s:
            return

        run.blocked_s = 0.0
        try:
            path = self._planner.replan(pose, run.target)
        except NoPathError:
            # Sealed by what the lasers see: keep the path, the progress timer decides.
            return

        run.reroute(path, pose)

    def _judge_aligning(self, run: DriveRun, pose: Pose) -> None:
        error_deg = self._aligner.error_deg(pose.heading_deg, run.target.heading_deg)
        if abs(error_deg) > self._rules.arrival_heading_tolerance_deg or not self._is_at_rest():
            return

        if pose.distance_to(run.target) > self._rules.arrival_position_tolerance_mm:
            # Braking carried the robot out of the tolerance: drive back in.
            run.phase = DrivePhase.FOLLOWING
            run.timer.restart(run.remaining_mm(pose))
            return

        self._arrive(run)
