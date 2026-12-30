from numpy.random import Generator  # noqa: TID251 (type only, the stream comes from SeedSource)

from nuuops_sim.app.planned_path_view import PlannedPathView
from nuuops_sim.app.robot_parts import RobotParts
from nuuops_sim.config import RobotProfile
from nuuops_sim.engine import (
    IRSimEngine,
    IRSimSceneBuilder,
    KeyboardDriveInput,
    KeyboardPersonInput,
    PlacementButtons,
    RenderMode,
)
from nuuops_sim.model import Pose, RobotBodySpec, WorldModel
from nuuops_sim.port import ManualDriveInput
from nuuops_sim.runtime import SeedSource, SimClock
from nuuops_sim.service import (
    BatteryModel,
    DockingController,
    EnvironmentModel,
    FootprintSweep,
    GlobalPlanner,
    LaserHitMapper,
    LaserNoiseModel,
    LaserSensor,
    LocalizationScoreModel,
    ManualDriver,
    MapReverseRoom,
    NavigationController,
    NavigationPlanner,
    NavigationRules,
    ObstacleSpeedLimiter,
    OccupancyGrid,
    PathFollower,
    RangeDeviceReader,
    RobotBody,
    RobotSensors,
    RobotTelemetrySource,
    RobotTemperatureModel,
    SpeedRamp,
    StaticMapRayCaster,
    StoppingDistanceModel,
    TaskDriver,
    rules_from_profile,
)

# Measured on Laser_1 of one parked LD-90 (896 s, 427 beams): each beam reports in 10 mm
# steps with a spread of 6.3 mm. Gaussian noise of 5.5 mm before the step gives that
# spread. Laser_2 was not measured and uses the same values.
LASER_RANGE_NOISE_STD_MM = 5.5
LASER_RANGE_STEP_MM = 10.0
# Not in the map or the profile, so it is assumed (see AGENTS.md on sources).
ASSUMED_LASER_DROPOUT_RATIO = 0.0


class RobotBuilder:
    """Builds the robot objects of one run: engine, body, sensors, navigation, docking.

    The placement buttons are not part of the robot. They go to the engine, which owns the
    window. So do the person keys, which then are the only keys of the window: the manual
    driver reads them too, and they drive the robot only while no person is placed.
    """

    def __init__(
        self,
        seeds: SeedSource,
        clock: SimClock,
        render_mode: RenderMode,
        trail_s: float,
        placement_buttons: PlacementButtons | None,
        person_keys: KeyboardPersonInput | None = None,
    ) -> None:
        self._seeds = seeds
        self._clock = clock
        self._render_mode = render_mode
        self._trail_s = trail_s
        self._placement_buttons = placement_buttons
        self._person_keys = person_keys

    def build(self, world: WorldModel, profile: RobotProfile, start_pose: Pose) -> RobotParts:
        body_spec = profile.to_body_spec()
        window_keys = self._window_keys()
        engine = IRSimEngine(
            IRSimSceneBuilder(
                self._render_mode,
                window_keys,
                self._trail_s,
                self._placement_buttons,
                map_ray_caster_type=StaticMapRayCaster,
            )
        )
        engine.reset(world, body_spec, start_pose)
        body = RobotBody(engine, body_spec, profile.watchdog_timeout_s.require("watchdog"))
        sensors = self._build_sensors(world, body_spec, engine)
        navigation = self._build_navigation(profile, world, body_spec, body, sensors)
        battery = BatteryModel(
            profile.low_charge_warning_percent.require("low_charge_warning"),
            refill_percent=_refill_percent(profile),
        )
        docking = DockingController(navigation, world.docks, battery, self._clock.now_us)
        telemetry_source = RobotTelemetrySource(
            navigation,
            body,
            sensors,
            battery,
            docking,
            EnvironmentModel(self._seeds.random_for("environment")),
            temperature=_temperature_model(profile, body_spec),
        )
        manual_driver = (
            None
            if window_keys is None
            else self._build_manual_driver(profile, body_spec, navigation, sensors, window_keys)
        )
        has_window = self._render_mode is RenderMode.WINDOW
        planned_path_view = PlannedPathView(navigation, engine) if has_window else None
        return RobotParts(
            engine,
            body,
            sensors,
            navigation,
            battery,
            docking,
            telemetry_source,
            RangeDeviceReader(sensors, body_spec.lasers),
            manual_driver,
            planned_path_view,
            engine if has_window else None,
        )

    def _window_keys(self) -> KeyboardDriveInput | KeyboardPersonInput | None:
        if self._render_mode is not RenderMode.WINDOW:
            return None
        # The arrows drive the robot and walk the person. One object must read them, so
        # that one held arrow never does both.
        if self._person_keys is not None:
            return self._person_keys
        return KeyboardDriveInput()

    def _build_sensors(
        self, world: WorldModel, body_spec: RobotBodySpec, engine: IRSimEngine
    ) -> RobotSensors:
        lasers = {
            laser.name: LaserSensor(
                laser,
                engine,
                LaserNoiseModel(
                    LASER_RANGE_NOISE_STD_MM,
                    ASSUMED_LASER_DROPOUT_RATIO,
                    self._seeds.random_for(f"laser:{laser.name}"),
                    range_step_mm=LASER_RANGE_STEP_MM,
                ),
            )
            for laser in body_spec.lasers
        }
        score_model = LocalizationScoreModel(StaticMapRayCaster(world))
        return RobotSensors(lasers, score_model, engine)

    def _build_manual_driver(
        self,
        profile: RobotProfile,
        body_spec: RobotBodySpec,
        navigation: NavigationController,
        sensors: RobotSensors,
        keyboard: ManualDriveInput,
    ) -> ManualDriver:
        laser_names = tuple(laser.name for laser in body_spec.lasers)
        limiter = ObstacleSpeedLimiter(
            body_spec, sensors, laser_names, self._stopping_model(profile, body_spec)
        )
        return ManualDriver(navigation, keyboard, body_spec, limiter)

    def _build_navigation(
        self,
        profile: RobotProfile,
        world: WorldModel,
        body_spec: RobotBodySpec,
        body: RobotBody,
        sensors: RobotSensors,
    ) -> NavigationController:
        laser_names = tuple(laser.name for laser in body_spec.lasers)
        planner = NavigationPlanner(
            world,
            GlobalPlanner(
                OccupancyGrid(
                    world,
                    _plan_radius_mm(profile),
                    cell_size_mm=profile.plan_resolution_mm.require("plan_resolution"),
                    preferred_clearance_mm=_preferred_clearance_mm(profile, body_spec),
                )
            ),
            LaserHitMapper(sensors, body_spec.lasers),
        )
        rules = rules_from_profile(profile)
        return NavigationController(
            planner,
            PathFollower(
                body_spec,
                sensors,
                laser_names,
                self._stopping_model(profile, body_spec),
                FootprintSweep(body_spec, _side_clearance(profile)),
            ),
            _task_driver(
                profile,
                world,
                body_spec,
                sensors,
                rules,
                random_stream=self._seeds.random_for("task"),
            ),
            body,
            sensors,
            rules,
            stamp_us_source=self._clock.now_us,
        )

    def _stopping_model(
        self, profile: RobotProfile, body_spec: RobotBodySpec
    ) -> StoppingDistanceModel:
        return StoppingDistanceModel(
            profile.front_clearance_mm.require("front_clearance"),
            profile.front_padding_at_slow_speed_mm.require("front_padding_at_slow_speed"),
            profile.front_padding_at_fast_speed_mm.require("front_padding_at_fast_speed"),
            profile.slow_speed_mm_s.require("slow_speed"),
            profile.fast_speed_mm_s.require("fast_speed"),
            body_spec.linear_deceleration_mm_s2,
        )


def _side_clearance(profile: RobotProfile) -> SpeedRamp:
    return SpeedRamp(
        profile.side_clearance_at_slow_speed_mm.require("side_clearance_at_slow_speed"),
        profile.side_clearance_at_fast_speed_mm.require("side_clearance_at_fast_speed"),
        profile.slow_speed_mm_s.require("slow_speed"),
        profile.fast_speed_mm_s.require("fast_speed"),
    )


def _task_driver(
    profile: RobotProfile,
    world: WorldModel,
    body_spec: RobotBodySpec,
    sensors: RobotSensors,
    rules: NavigationRules,
    *,
    random_stream: Generator,
) -> TaskDriver:
    # The task list gives only a front clearance, so the speed padding is taken as 0 (assumed).
    stopping_model = StoppingDistanceModel(
        profile.task_front_clearance_mm.require("task_front_clearance_mm"),
        0.0,
        0.0,
        profile.slow_speed_mm_s.require("slow_speed"),
        profile.fast_speed_mm_s.require("fast_speed"),
        body_spec.linear_deceleration_mm_s2,
    )
    front_clearance_mm = profile.task_front_clearance_mm.require("task_front_clearance_mm")
    side_clearance_mm = profile.task_side_clearance_mm.require("task_side_clearance_mm")
    limiter = ObstacleSpeedLimiter(
        body_spec,
        sensors,
        tuple(laser.name for laser in body_spec.lasers),
        stopping_model,
        side_clearance_mm=side_clearance_mm,
    )
    # Assumed: a move back keeps the front clearance behind it. The task list has no rear one.
    reverse_room = MapReverseRoom(
        world,
        body_spec,
        end_clearance_mm=front_clearance_mm,
        side_clearance_mm=side_clearance_mm,
    )
    return TaskDriver(
        rules, limiter, reverse_room, body_spec.linear_deceleration_mm_s2, random_stream
    )


def _refill_percent(profile: RobotProfile) -> float | None:
    refill = profile.battery_refill_percent
    if refill is None:
        return None
    return refill.require("battery_refill_percent")


def _temperature_model(
    profile: RobotProfile, body_spec: RobotBodySpec
) -> RobotTemperatureModel | None:
    idle_deg_c = profile.idle_temperature_deg_c.value
    if idle_deg_c is None:
        return None
    return RobotTemperatureModel(
        idle_deg_c,
        profile.drive_temperature_rise_deg_c.require("drive_temperature_rise"),
        profile.temperature_time_constant_s.require("temperature_time_constant"),
        body_spec.max_linear_velocity_mm_s,
    )


def _plan_radius_mm(profile: RobotProfile) -> float:
    # Map UseRadiusForPlan text: the planner takes the robot as a circle of half the width, or of
    # the turn radius when the flag is true. Half the width lets it plan through tight spots.
    if profile.use_radius_for_plan.require("use_radius_for_plan"):
        return profile.turn_radius_mm.require("turn_radius")
    return profile.footprint_width_mm.require("footprint_width") / 2


def _preferred_clearance_mm(profile: RobotProfile, body_spec: RobotBodySpec) -> float:
    # The grid measures from the robot centre. PlanFreeSpace is from the side of the robot.
    plan_free_space_mm = profile.plan_free_space_mm.require("plan_free_space")
    return body_spec.footprint_width_mm / 2 + plan_free_space_mm
