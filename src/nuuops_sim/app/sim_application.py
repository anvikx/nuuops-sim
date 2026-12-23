import asyncio
import signal

from nuuops_sim.api import ControlApi, ControlRouter
from nuuops_sim.app.clicked_obstacle_placer import ClickedObstaclePlacer
from nuuops_sim.app.manual_person_recorder import ManualPersonRecorder
from nuuops_sim.app.person_control import PersonControl
from nuuops_sim.app.robot_builder import RobotBuilder
from nuuops_sim.app.robot_contact_check import RobotContactCheck
from nuuops_sim.app.robot_parts import RobotParts
from nuuops_sim.app.run_mode import RunMode
from nuuops_sim.app.sim_controller import SimController
from nuuops_sim.app.sim_graph import SimGraph
from nuuops_sim.app.sim_options import SimOptions
from nuuops_sim.app.wall_clock import WallClock
from nuuops_sim.config import (
    RobotProfile,
    RobotProfileLoader,
    ScenarioLoader,
    ScenarioSpec,
)
from nuuops_sim.engine import KeyboardPersonInput, PlacementButtons, RenderMode
from nuuops_sim.importer.aria_map_importer import AriaMapImporter
from nuuops_sim.importer.map_config_reader import MapConfigReader
from nuuops_sim.log.run_log_writer import RunLogWriter
from nuuops_sim.model import ManualPersonSpec, WorldModel
from nuuops_sim.port.telemetry_port import TelemetryPort
from nuuops_sim.protocol import (
    ArclCommandExecutor,
    ArclCommandParser,
    ArclEventRelay,
    ArclLineFormatter,
    ArclServer,
    ArnetCatalog,
    ArnetRequestHandler,
    ArnetServer,
    LaserCurrentHandler,
    LocStateHandler,
    UpdateNumbersHandler,
)
from nuuops_sim.protocol.fiware_connection import FiwareConnection
from nuuops_sim.protocol.fiware_entity_ids import FiwareEntityIds
from nuuops_sim.protocol.mqtt_device_clock import MqttDeviceClock
from nuuops_sim.protocol.mqtt_payload_builder import MqttPayloadBuilder
from nuuops_sim.protocol.mqtt_telemetry_publisher import MqttTelemetryPublisher
from nuuops_sim.protocol.mqtt_topics import LOCALIZATION_SCORE_REQUEST_TOPIC
from nuuops_sim.protocol.ngsi_ld_http_client import NgsiLdHttpClient
from nuuops_sim.protocol.paho_mqtt_connection import PahoMqttConnection
from nuuops_sim.protocol.sensor_entity_builder import SensorEntityBuilder
from nuuops_sim.protocol.sensor_entity_writer import SensorEntityWriter
from nuuops_sim.runtime import (
    AfterSensorStepper,
    CommandInbox,
    FreeRunPacer,
    Pacer,
    RealTimePacer,
    SeedSource,
    SimClock,
    SimRuntime,
    TickParticipants,
)
from nuuops_sim.scenario.arcl_lines_in_order_evaluator import ArclLinesInOrderEvaluator
from nuuops_sim.scenario.fault_targets import FaultTargets
from nuuops_sim.scenario.obstacle_scheduler import ObstacleScheduler
from nuuops_sim.scenario.scenario_result import ScenarioResult
from nuuops_sim.scenario.scenario_runner import ScenarioRunner
from nuuops_sim.scenario.scripted_command_player import ScriptedCommandPlayer
from nuuops_sim.scenario.scripted_scenario_hooks import ScriptedScenarioHooks
from nuuops_sim.scenario.scripted_wire_tap import ScriptedWireTap
from nuuops_sim.service import (
    BodyClearance,
    ManualPerson,
    ObstacleSet,
    PeopleModel,
    WanderGoalPicker,
)

PROFILES_DIR_NAME = "profiles"
MAPS_DIR_NAME = "maps"
RUNS_DIR_NAME = "runs"
PROFILE_SUFFIX = ".yaml"
MAP_SUFFIX = ".map"
RUN_LOG_SUFFIX = ".jsonl"
HALF = 0.5
NO_ELAPSED_TIME_S = 0.0
# Not in the map or the profile, so it is assumed (see AGENTS.md on sources).
ASSUMED_PERSON_RADIUS_MM = 250.0


class SimApplication:
    """Composition root: the only class that builds objects. Builds from one scenario file,
    runs it and returns the check result.

    Object graph (arrows point from the user to the used):

        ArclServer -> CommandInbox -> SimRuntime tick loop
        ArclCommandExecutor -> NavigationController -> RobotBody -> IRSimEngine
        DockingController -> NavigationController, RobotTelemetrySource -> DockingController
        ScriptedScenarioHooks -> ScenarioRunner + ScriptedCommandPlayer -> CommandInbox
        ArclEventRelay listens to NavigationController and DockingController
    """

    def __init__(self, options: SimOptions) -> None:
        self._options = options
        self._control_bound_port: int | None = None
        self._arnet_bound_port: int | None = None

    async def run(self) -> ScenarioResult:
        """Start the servers, run the tick loop, and always stop them and close the log."""
        graph = self._build()
        loop = asyncio.get_running_loop()
        # docker stop sends SIGTERM: stop the tick loop so the finally block closes everything.
        loop.add_signal_handler(signal.SIGTERM, graph.runtime.stop)
        try:
            await self._start(graph)
            await graph.runtime.run()
        finally:
            loop.remove_signal_handler(signal.SIGTERM)
            await self._stop(graph)
        return graph.scenario_runner.result()

    @property
    def control_bound_port(self) -> int | None:
        """The port the control API listens on, or None while it is off or not started."""
        return self._control_bound_port

    @property
    def arnet_bound_port(self) -> int | None:
        """The port the ArNetworking server listens on, or None while it is off or not started."""
        return self._arnet_bound_port

    async def _start(self, graph: SimGraph) -> None:
        await graph.server.start()
        if graph.control_api is not None:
            await graph.control_api.start()
            self._control_bound_port = graph.control_api.bound_port
        if graph.entity_writer is not None:
            graph.entity_writer.start()
        if graph.mqtt_publisher is not None:
            graph.mqtt_publisher.start()
        self._prepare_first_snapshot(graph)
        # After the first snapshot: a one-shot request is answered at once, also before tick 1.
        if graph.arnet_server is not None:
            await graph.arnet_server.start()
            self._arnet_bound_port = graph.arnet_server.bound_port
        if self._options.is_paused_at_start:
            graph.runtime.pause()

    async def _stop(self, graph: SimGraph) -> None:
        try:
            await self._stop_mqtt(graph)
        finally:
            await self._stop_servers(graph)

    async def _stop_mqtt(self, graph: SimGraph) -> None:
        if graph.mqtt_publisher is None:
            return
        # paho joins its network thread, which can wait out a connect to a dead broker.
        await asyncio.to_thread(graph.mqtt_publisher.stop)

    async def _stop_servers(self, graph: SimGraph) -> None:
        if graph.entity_writer is not None:
            await graph.entity_writer.stop()
        if graph.control_api is not None:
            await graph.control_api.stop()
        if graph.arnet_server is not None:
            await graph.arnet_server.stop()
        await graph.server.stop()
        graph.run_log.close()

    def _prepare_first_snapshot(self, graph: SimGraph) -> None:
        # snapshot() raises before the first telemetry step, and a client status command can
        # reach it in tick 1 step 3, before any after-sensor step. SimRuntime has no hook for
        # this, so the scan is primed here and again by SimRuntime (the second prime at the
        # same stamp only redraws noise, deterministically).
        graph.sensors.prime(0)
        graph.telemetry_source.step(NO_ELAPSED_TIME_S)

    def _build(self) -> SimGraph:
        options = self._options
        spec = ScenarioLoader().load(options.scenario_path)
        map_path = options.root_dir / MAPS_DIR_NAME / f"{spec.map_name}{MAP_SUFFIX}"
        profile_path = (
            options.root_dir / PROFILES_DIR_NAME / (f"{spec.robot_profile_name}{PROFILE_SUFFIX}")
        )
        profile = RobotProfileLoader().load(profile_path, MapConfigReader().read(map_path))
        world = AriaMapImporter().load(map_path)
        return self._build_graph(spec, profile, world)

    def _build_graph(
        self, spec: ScenarioSpec, profile: RobotProfile, world: WorldModel
    ) -> SimGraph:
        clock = SimClock()
        seeds = SeedSource(spec.seed)
        options = self._options
        placement_buttons = PlacementButtons() if options.render_mode is RenderMode.WINDOW else None
        is_person_manual = options.person_control is PersonControl.MANUAL
        person_keys = KeyboardPersonInput() if is_person_manual else None
        robot = RobotBuilder(
            seeds, clock, options.render_mode, options.trail_s, placement_buttons, person_keys
        ).build(world, profile, spec.to_pose())
        manual_person = (
            None
            if person_keys is None
            else self._build_manual_person(person_keys, world, profile, robot)
        )
        obstacles = ObstacleSet(self._build_people(spec, world, seeds), manual_person)
        placer = (
            None
            if placement_buttons is None
            # With a key-walked person, a clicked person is that one and not a wanderer.
            else ClickedObstaclePlacer(
                placement_buttons, obstacles, None if manual_person is None else obstacles
            )
        )

        inbox = CommandInbox()
        server = self._build_server(inbox)
        formatter = ArclLineFormatter()
        executor = ArclCommandExecutor(
            robot.navigation,
            robot.telemetry_source,
            world,
            robot.range_devices,
            server,
            formatter,
        )
        self._relay_events(robot, server, formatter)

        mqtt_publisher = self._build_mqtt_publisher(robot.telemetry_source, formatter)
        arnet_server = self._build_arnet_server(robot, profile)
        targets = FaultTargets(
            server, robot.sensors, robot.navigation, mqtt_publisher, arnet_server
        )
        runner = self._build_scenario(spec, robot, server, targets, formatter)
        hooks = self._build_hooks(spec, runner, inbox, obstacles)
        entity_writer = self._build_entity_writer(robot.telemetry_source)
        after_sensors = self._after_sensor_steppers(
            robot, placer, entity_writer, mqtt_publisher, arnet_server
        )
        run_log = self._open_run_log(spec)
        if manual_person is not None:
            recorder = ManualPersonRecorder(manual_person, robot.engine, clock, run_log)
            contact_check = RobotContactCheck(manual_person, clock, runner)
            # Before the placer. A person clicked in this tick reaches the engine in the
            # next tick, so no scan of this tick has it. A record of this tick would give
            # the ground truth one tick before the laser can see the person.
            after_sensors = (recorder, contact_check, *after_sensors)
        participants = TickParticipants(
            inbox,
            executor,
            obstacles,
            robot.navigation,
            robot.body,
            robot.engine,
            robot.sensors,
            server,
            after_sensors,
            robot.manual_driver,
            robot.frame_drawer,
            person_keys,
        )
        runtime = SimRuntime(clock, self._build_pacer(), participants, hooks, run_log)
        # Without a window the sim would run on unseen, and only kill could end it.
        robot.engine.on_window_closed(runtime.stop)
        control_api = self._build_control_api(spec, runtime, clock, runner, run_log, obstacles)
        return SimGraph(
            runtime,
            server,
            runner,
            run_log,
            robot.sensors,
            robot.telemetry_source,
            entity_writer,
            mqtt_publisher,
            control_api,
            arnet_server,
        )

    def _build_manual_person(
        self,
        person_keys: KeyboardPersonInput,
        world: WorldModel,
        profile: RobotProfile,
        robot: RobotParts,
    ) -> ManualPerson:
        return ManualPerson(
            person_keys,
            BodyClearance(world, ASSUMED_PERSON_RADIUS_MM),
            robot.engine,
            profile.to_body_spec(),
            ManualPersonSpec(ASSUMED_PERSON_RADIUS_MM),
        )

    def _build_people(
        self, spec: ScenarioSpec, world: WorldModel, seeds: SeedSource
    ) -> PeopleModel:
        plans = tuple(person.to_plan() for person in spec.people)
        goal_picker = WanderGoalPicker(world, ASSUMED_PERSON_RADIUS_MM, seeds.random_for("wander"))
        return PeopleModel(
            plans,
            world.line_segments_mm,
            seeds.random_for("people"),
            ASSUMED_PERSON_RADIUS_MM,
            goal_picker,
        )

    def _build_server(self, inbox: CommandInbox) -> ArclServer:
        options = self._options
        return ArclServer(options.arcl_host, options.arcl_port, options.arcl_password, inbox)

    def _relay_events(
        self, robot: RobotParts, server: ArclServer, formatter: ArclLineFormatter
    ) -> None:
        # Navigation events come from two sources: the controller and the docking states.
        relay = ArclEventRelay(server, formatter)
        robot.navigation.add_listener(relay)
        robot.docking.add_listener(relay)

    def _build_scenario(
        self,
        spec: ScenarioSpec,
        robot: RobotParts,
        server: ArclServer,
        targets: FaultTargets,
        formatter: ArclLineFormatter,
    ) -> ScenarioRunner:
        evaluators = [
            ArclLinesInOrderEvaluator(f"arcl_lines_in_order[{index}]", check)
            for index, check in enumerate(spec.checks)
        ]
        for evaluator in evaluators:
            server.add_line_listener(evaluator)
        runner = ScenarioRunner(spec.name, spec.faults, targets, evaluators)
        # Previously only free run had the tap. broadcast sends only to logged in sessions, so
        # a real time run with no client failed every line check.
        tap = ScriptedWireTap(formatter, evaluators, server.has_logged_in_session)
        robot.navigation.add_listener(tap)
        robot.docking.add_listener(tap)
        return runner

    def _build_hooks(
        self,
        spec: ScenarioSpec,
        runner: ScenarioRunner,
        inbox: CommandInbox,
        obstacles: ObstacleSet,
    ) -> ScriptedScenarioHooks:
        player = ScriptedCommandPlayer(spec.commands, ArclCommandParser(), inbox)
        scheduler = ObstacleScheduler(spec.obstacles, obstacles)
        return ScriptedScenarioHooks(runner, player, scheduler)

    def _after_sensor_steppers(
        self,
        robot: RobotParts,
        placer: ClickedObstaclePlacer | None,
        entity_writer: SensorEntityWriter | None,
        mqtt_publisher: MqttTelemetryPublisher | None,
        arnet_server: ArnetServer | None,
    ) -> tuple[AfterSensorStepper, ...]:
        steppers: list[AfterSensorStepper] = [
            robot.docking,
            robot.telemetry_source,
            # Before the protocol steppers, which send the points of this tick.
            robot.range_devices,
        ]
        if robot.planned_path_view is not None:
            steppers.append(robot.planned_path_view)
        # Only with the sim window, where obstacles can be placed with the mouse.
        if placer is not None:
            steppers.append(placer)
        # Orion-LD writer is opt in (--orion-url). It reads the snapshot, so it runs last.
        if entity_writer is not None:
            steppers.append(entity_writer)
        # MQTT is opt in too (--mqtt-url), and also reads the snapshot.
        if mqtt_publisher is not None:
            steppers.append(mqtt_publisher)
        # ArNetworking is opt in (--arnet-port). It sends the scan points and the snapshot.
        if arnet_server is not None:
            steppers.append(arnet_server)
        return tuple(steppers)

    def _build_control_api(
        self,
        spec: ScenarioSpec,
        runtime: SimRuntime,
        clock: SimClock,
        runner: ScenarioRunner,
        run_log: RunLogWriter,
        obstacles: ObstacleSet,
    ) -> ControlApi | None:
        options = self._options
        if options.control_port is None:
            return None
        controller = SimController(spec.name, options.mode, runtime, clock, runner, run_log)
        router = ControlRouter(controller, obstacles)
        return ControlApi(options.control_host, options.control_port, router)

    def _build_entity_writer(self, telemetry: TelemetryPort) -> SensorEntityWriter | None:
        orion_url = self._options.orion_url
        if orion_url is None:
            return None
        client = NgsiLdHttpClient(FiwareConnection(base_url=orion_url))
        builder = SensorEntityBuilder(FiwareEntityIds())
        return SensorEntityWriter(telemetry, builder, client, WallClock().now)

    def _build_mqtt_publisher(
        self, telemetry: TelemetryPort, formatter: ArclLineFormatter
    ) -> MqttTelemetryPublisher | None:
        settings = self._options.mqtt_settings
        if settings is None:
            return None
        connection = PahoMqttConnection(settings, (LOCALIZATION_SCORE_REQUEST_TOPIC,))
        return MqttTelemetryPublisher(
            telemetry, connection, MqttPayloadBuilder(formatter), MqttDeviceClock(WallClock().now)
        )

    def _build_arnet_server(self, robot: RobotParts, profile: RobotProfile) -> ArnetServer | None:
        settings = self._options.arnet_settings
        if settings is None:
            return None
        telemetry = robot.telemetry_source
        pass_score = profile.localization_pass_score.require("localization_pass_score")
        handlers: list[ArnetRequestHandler] = [
            LaserCurrentHandler(robot.range_devices, device_name)
            for device_name in robot.range_devices.device_names()
        ]
        handlers += [UpdateNumbersHandler(telemetry), LocStateHandler(telemetry, pass_score)]
        # Only the lasers of this profile are listed. A laser with no robot catalog entry
        # fails in ArnetServer, at start, with both name lists in the error.
        served_names = {handler.name for handler in handlers}
        catalog = ArnetCatalog.of_served_entries(served_names)
        return ArnetServer(settings.host, settings.port, settings.credentials, handlers, catalog)

    def _build_pacer(self) -> Pacer:
        if self._options.mode is RunMode.REAL_TIME:
            return RealTimePacer()
        return FreeRunPacer()

    def _open_run_log(self, spec: ScenarioSpec) -> RunLogWriter:
        path = self._options.run_log_path or (
            self._options.root_dir / RUNS_DIR_NAME / f"{spec.name}{RUN_LOG_SUFFIX}"
        )
        path.parent.mkdir(parents=True, exist_ok=True)
        run_log = RunLogWriter(path)
        run_log.open({"scenario": spec.name, "seed": spec.seed, "mode": self._options.mode.value})
        return run_log
