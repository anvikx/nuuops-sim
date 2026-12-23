# Architecture

All parts run on one asyncio event loop. A fixed order tick loop advances a virtual clock by 0.1 s per tick.

```mermaid
flowchart TD
    arclClient["ARCL clients (NuuOps)"] --> arclServer["ArclServer (protocol)"]
    httpClient["HTTP client"] --> controlApi["ControlApi (api)"]
    arclServer --> runtime["SimRuntime tick loop (runtime)"]
    controlApi --> runtime
    runtime --> entityWriter["SensorEntityWriter (protocol)"]
    entityWriter --> orion["Orion-LD"]
    runtime --> navigation["NavigationController<br/>planner, path follower"]
    runtime --> body["RobotBody<br/>drive base"]
    runtime --> sensors["RobotSensors<br/>lasers, localization"]
    navigation --> enginePort["SimEnginePort"]
    body --> enginePort
    sensors --> enginePort
    enginePort --> engine["IRSimEngine (engine)"]
```

Tick order:

1. Apply due faults, scripted commands and scheduled obstacles.
2. Run the queued ARCL commands.
3. Step keyboard driving (window only).
4. Move the people and carts and pass all obstacle poses to the engine.
5. Navigation sets the drive command, and the body applies limits, ramps and the watchdog.
6. The engine steps the world.
7. Sensors read the new world. Then docking, telemetry, the Orion-LD writer, the MQTT publisher and the ArNetworking server step.
8. Navigation judges the result (arrival, failure, end of a stop).
9. Flush ARCL output, write the tick record, evaluate checks.
10. On every 2nd tick, redraw the window (window only). This step is last, because a draw blocks the event loop and the replies of the tick are already sent.

The tick loop is in `runtime/sim_runtime.py`. `app/sim_application.py` builds the objects that it steps.

## Path of an ARCL command

```mermaid
flowchart TD
    tcpLine["TCP line"] --> session["ArclSession"]
    session --> parser["ArclCommandParser"]
    parser --> inbox["CommandInbox (any time)"]
    inbox -- "tick step 2: drain inbox" --> executor["ArclCommandExecutor"]
    executor -- "motion" --> navigationPort["NavigationPort"]
    executor -- "queries" --> queryPorts["TelemetryPort, WorldModel"]
    queryPorts --> reply["Reply to that session"]
    navigationPort --> navigation["NavigationController"]
    navigation --> event["NavigationEvent"]
    event --> relay["ArclEventRelay"]
    relay --> broadcast["Broadcast to all sessions"]
```

1. `protocol/ArclSession` reads one line and `ArclCommandParser` makes a typed command. The parser never raises. A bad line becomes `UnknownCommand` or `MalformedCommand`.
2. The session puts the command in `runtime/CommandInbox`. Commands wait there until the next tick, so a run does not depend on when TCP data arrives.
3. In tick step 2, `ArclCommandExecutor` runs each command. A motion command calls `NavigationPort`. A query reads `TelemetryPort` or the `WorldModel`, and `ArclLineFormatter` makes the reply lines.
4. `NavigationController` sends navigation events ("Going to", "Arrived at"). `ArclEventRelay` formats them and broadcasts them to all logged in clients.
5. Output lines wait in `protocol/ArclOutbox` until tick step 9. ARCL link faults (delay, drop, reorder) act there.

Faults go a similar path. `scenario/ScenarioRunner` applies due faults in tick step 1. It calls a fault target port (`ArclFaultTarget`, `SensorFaultTarget`, `NavigationFaultTarget`, `MqttFaultTarget`, `ArnetFaultTarget`).

## Layers

From top to bottom. A layer imports only the layers below it. import-linter enforces this.

| Layer                       | Role                                                                                                                   |
| --------------------------- | ---------------------------------------------------------------------------------------------------------------------- |
| `app`                       | Composition root and CLI. The only place that builds objects.                                                          |
| `api`                       | HTTP control API.                                                                                                      |
| `scenario`, `runtime`       | Scenario runner and checks. Tick loop, clock, pacer, seeds.                                                            |
| `protocol`                  | ARCL server, parser, formatter. NGSI-LD writer. ArNetworking server (`arnet_*`). Reaches the robot only through ports. |
| `service`, `engine`         | Robot models. The IR-SIM adapter, the only code that imports IR-SIM.                                                   |
| `importer`, `config`, `log` | Map importer, YAML config, run log.                                                                                    |
| `port`                      | Abstract interfaces between layers.                                                                                    |
| `event`                     | Navigation events.                                                                                                     |
| `model`                     | Immutable value objects.                                                                                               |

Repeatable runs: sim code does not use wall time, `time.sleep` or global random. Ruff bans these APIs. Every random source comes from the scenario seed, and the clock is virtual. See [Development](development.md#rules-that-the-check-enforces).

## Ports

The ports in `port/` are abstract classes. They let an upper layer use the robot without an import of `service` or `engine`.

| Port                     | Implemented by                              | Used by                                                   |
| ------------------------ | ------------------------------------------- | --------------------------------------------------------- |
| `SimEnginePort`          | `engine/IRSimEngine`                        | Body, sensors, runtime                                    |
| `NavigationPort`         | `service/NavigationController`              | ARCL executor                                             |
| `TelemetryPort`          | `service/RobotTelemetrySource`              | ARCL queries, MQTT publisher, Orion-LD writer             |
| `BodyPort`, `SensorPort` | `service/RobotBody`, `service/RobotSensors` | Navigation and telemetry                                  |
| `ObstacleTarget`         | `service/ObstacleSet`                       | Scenario obstacle scheduler, control API, mouse placement |
| `ManualDriveInput`       | `engine/KeyboardDriveInput`, `engine/KeyboardPersonInput` | `service/ManualDriver`                      |
| `*FaultTarget`           | The part that the fault acts on             | `scenario/ScenarioRunner`                                 |

## Run log

Each run writes a JSON Lines file, `runs/<scenario>.jsonl` by default (`--run-log`). The writer flushes the file after each record.

The first line is the header. Then there is one `tick` record for each tick:

```json
{"type":"header","scenario":"goto-arrive","seed":1,"mode":"free_run"}
{"type":"tick","stamp_us":100000,"payload":{"tick_count":1,"x_mm":5892.103973064245,"y_mm":-2546.00180227438,"heading_deg":88.35954258799654}}
```

With `--manual-person`, each tick in which the engine has the legs of the placed person also has a `manual_person` record. The first one is in the tick after the click, because the click comes after the scan of its tick. The record has: `tick_count`, `person_id`, the body centre `x_mm` and `y_mm`, `heading_deg`, `leg_centres_mm`, the key request `move_x_sign` and `move_y_sign`, the true robot pose `robot_x_mm`, `robot_y_mm` and `robot_heading_deg`, and `is_touching_robot`.

The pose is the true pose from the engine, not the localized pose. Read the log in code with `log/RunLogReader`, or page through it with `GET /log` on the [control API](control-api.md).

## Project layout

```text
src/nuuops_sim/   simulator package (see above)
tests/unit/       unit tests, one folder per package
tests/protocol/   ARCL, MQTT and NGSI-LD tests
tests/api/        control API tests
tests/contract/   tests that each engine adapter must pass
tests/broker/     MQTT round trip with a real broker (marker broker)
tests/golden/     empty, reserved for ARCL logs recorded on the robot
scenarios/        scenario YAML files
profiles/         robot profiles
maps/             ARIA map files
docker/           compose file, JSON-LD context, QuantumLeap subscription
tools/            structure checker (check_structure.py)
runs/             run logs (made at run time)
```
