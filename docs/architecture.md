# Architecture

All parts run on one asyncio event loop. A fixed order tick loop advances a virtual clock by 0.1 s per tick.

```text
   ARCL clients (NuuOps)          HTTP client              Orion-LD
            |                          |                       ^
            v                          v                       |
    +---------------+          +--------------+      +------------------+
    |  ArclServer   |          |  ControlApi  |      | SensorEntity     |
    |  (protocol)   |          |  (api)       |      | Writer (protocol)|
    +-------+-------+          +------+-------+      +---------+--------+
            |                         |                        |
            v                         v                        |
    +--------------------------------------------------------+ |
    |             SimRuntime tick loop (runtime)             |-+
    +----------------------------+---------------------------+
                                 |
         +-----------------------+-----------------------+
         v                       v                       v
  NavigationController       RobotBody             RobotSensors
  planner, path follower     drive base            lasers, localization
         \                       |                       /
          +----------------------+----------------------+
                                 v
                SimEnginePort -> IRSimEngine (engine)
```

Tick order:

1. Apply due faults, scripted commands and scheduled obstacles.
2. Run the queued ARCL commands.
3. Step keyboard driving (window only).
4. Move the people and carts and pass all obstacle poses to the engine.
5. Navigation sets the drive command, and the body applies limits, ramps and the watchdog.
6. The engine steps the world.
7. Sensors read the new world. Then docking, telemetry, the Orion-LD writer and the MQTT publisher step.
8. Navigation judges the result (arrival, failure, end of a stop).
9. Flush ARCL output, write the tick record, evaluate checks.

Layers, from top to bottom. A layer imports only the layers below it. import-linter enforces this.

| Layer                       | Role                                                                                  |
| --------------------------- | ------------------------------------------------------------------------------------- |
| `app`                       | Composition root and CLI. The only place that builds objects.                         |
| `api`                       | HTTP control API.                                                                     |
| `scenario`, `runtime`       | Scenario runner and checks. Tick loop, clock, pacer, seeds.                           |
| `protocol`                  | ARCL server, parser, formatter. NGSI-LD writer. Reaches the robot only through ports. |
| `service`, `engine`         | Robot models. The IR-SIM adapter, the only code that imports IR-SIM.                  |
| `importer`, `config`, `log` | Map importer, YAML config, run log.                                                   |
| `port`                      | Abstract interfaces between layers.                                                   |
| `event`                     | Navigation events.                                                                    |
| `model`                     | Immutable value objects.                                                              |

Repeatable runs: sim code does not use wall time, `time.sleep` or global random. Ruff bans these APIs. Every random source comes from the scenario seed, and the clock is virtual.

## Project layout

```text
src/nuuops_sim/   simulator package (see above)
tests/unit/       unit tests, one folder per package
scenarios/        scenario YAML files
profiles/         robot profiles
maps/             ARIA map files
docker/           compose file, JSON-LD context, QuantumLeap subscription
tools/            structure checker
runs/             run logs (made at run time)
```
