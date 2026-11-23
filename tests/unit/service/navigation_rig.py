from collections.abc import Callable

from nuuops_sim.event import NavigationEvent, NavigationEventListener
from nuuops_sim.model import RobotBodySpec
from nuuops_sim.port import SensorPort, SimEnginePort
from nuuops_sim.runtime import SeedSource
from nuuops_sim.service import (
    FootprintSweep,
    GlobalPlanner,
    LaserHitMapper,
    MapReverseRoom,
    NavigationController,
    NavigationPlanner,
    NavigationRules,
    ObstacleSpeedLimiter,
    OccupancyGrid,
    PathFollower,
    RobotBody,
    SpeedRamp,
    StoppingDistanceModel,
    TaskDriver,
)

TICK_S = 0.1
US_PER_S = 1_000_000
WATCHDOG_TIMEOUT_S = 0.5
FRONT_CLEARANCE_MM = 100.0
PADDING_SLOW_MM = 50.0
PADDING_FAST_MM = 100.0
SLOW_SPEED_MM_S = 300.0
FAST_SPEED_MM_S = 800.0
INFLATION_RADIUS_MM = 348.0
SIDE_CLEARANCE_SLOW_MM = 50.0
SIDE_CLEARANCE_FAST_MM = 75.0
TASK_FRONT_CLEARANCE_MM = 200.0
TASK_SIDE_CLEARANCE_MM = 50.0
RULES = NavigationRules(
    arrival_position_tolerance_mm=100.0,
    arrival_heading_tolerance_deg=2.0,
    seconds_to_fail_s=15.0,
    replan_attempt_limit=2,
    goal_occupied_fail_distance_mm=1000.0,
    goal_occupied_radius_mm=250.0,
    max_turn_deg_s=120.0,
    turn_deceleration_deg_s2=150.0,
    drive_command_timeout_s=WATCHDOG_TIMEOUT_S,
    task_move_speed_mm_s=400.0,
    task_reverse_speed_mm_s=150.0,
    task_blocked_fail_s=2.0,
)


class RecordingListener(NavigationEventListener):
    def __init__(self) -> None:
        self.events: list[NavigationEvent] = []

    def on_navigation_event(self, event: NavigationEvent) -> None:
        self.events.append(event)

    def event_types(self) -> list[type]:
        return [type(event) for event in self.events]


class NavigationRig:
    """The controller with a real body, follower and planner, ticked in the tick loop order.

    after_engine stands for the sensor step: it gets dt_s and the stamp in microseconds.
    """

    # Four parts of the scene, and three optional settings that are keyword only.
    def __init__(  # noqa: PLR0913
        self,
        world,
        engine: SimEnginePort,
        spec: RobotBodySpec,
        sensors: SensorPort,
        *,
        after_engine: Callable[[float, int], None] | None = None,
        rules: NavigationRules = RULES,
        seed: int = 0,
    ) -> None:
        self.engine = engine
        self.sensors = sensors
        self.body = RobotBody(engine, spec, WATCHDOG_TIMEOUT_S)
        self.listener = RecordingListener()
        self.tick_count = 0
        self._after_engine = after_engine
        self.stopping = stopping = StoppingDistanceModel(
            FRONT_CLEARANCE_MM,
            PADDING_SLOW_MM,
            PADDING_FAST_MM,
            SLOW_SPEED_MM_S,
            FAST_SPEED_MM_S,
            spec.linear_deceleration_mm_s2,
        )
        self.laser_names = tuple(laser.name for laser in spec.lasers)
        side_clearance = SpeedRamp(
            SIDE_CLEARANCE_SLOW_MM, SIDE_CLEARANCE_FAST_MM, SLOW_SPEED_MM_S, FAST_SPEED_MM_S
        )
        follower = PathFollower(
            spec, sensors, self.laser_names, stopping, FootprintSweep(spec, side_clearance)
        )
        self.planner = NavigationPlanner(
            world,
            # The radius the app plans with when the map UseRadiusForPlan is false.
            GlobalPlanner(OccupancyGrid(world, spec.footprint_width_mm / 2)),
            LaserHitMapper(sensors, spec.lasers),
        )
        self.controller = NavigationController(
            self.planner,
            follower,
            self._task_driver(world, spec, sensors, rules, seed),
            self.body,
            sensors,
            rules,
            stamp_us_source=lambda: self.stamp_us,
        )
        self.controller.add_listener(self.listener)

    def _task_driver(
        self,
        world,
        spec: RobotBodySpec,
        sensors: SensorPort,
        rules: NavigationRules,
        seed: int,
    ) -> TaskDriver:
        # The task list gives a front clearance only, so the padding is 0.
        stopping = StoppingDistanceModel(
            TASK_FRONT_CLEARANCE_MM,
            0.0,
            0.0,
            SLOW_SPEED_MM_S,
            FAST_SPEED_MM_S,
            spec.linear_deceleration_mm_s2,
        )
        limiter = ObstacleSpeedLimiter(
            spec, sensors, self.laser_names, stopping, side_clearance_mm=TASK_SIDE_CLEARANCE_MM
        )
        reverse_room = MapReverseRoom(
            world,
            spec,
            end_clearance_mm=TASK_FRONT_CLEARANCE_MM,
            side_clearance_mm=TASK_SIDE_CLEARANCE_MM,
        )
        return TaskDriver(
            rules,
            limiter,
            reverse_room,
            spec.linear_deceleration_mm_s2,
            SeedSource(seed).random_for("task"),
        )

    @property
    def stamp_us(self) -> int:
        return round(self.tick_count * TICK_S * US_PER_S)

    @property
    def elapsed_s(self) -> float:
        return self.tick_count * TICK_S

    def tick(self) -> None:
        self.controller.step(TICK_S)
        self.body.step(TICK_S)
        self.engine.step(TICK_S)
        self.tick_count += 1
        if self._after_engine is not None:
            self._after_engine(TICK_S, self.stamp_us)
        self.controller.post_step()

    def run_until(self, event_type: type, limit_s: float) -> None:
        """Tick until an event of event_type arrived. Stops at limit_s either way."""
        limit_ticks = round(limit_s / TICK_S)
        for _ in range(limit_ticks):
            if event_type in self.listener.event_types():
                return
            self.tick()

    def run_for(self, duration_s: float) -> None:
        for _ in range(round(duration_s / TICK_S)):
            self.tick()
