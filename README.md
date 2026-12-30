# nuuops-sim

A simulated Omron LD-90 mobile robot that speaks ARCL over TCP. NuuOps (or any ARCL client) connects to it and controls it the same way as the real robot.

The simulator loads a real MobilePlanner map and plans and follows paths. It simulates the drive base, the lasers and the localization score, and it moves people with a social force model. It sends the same ARCL replies and events as the robot. It can also write sensor entities to a FIWARE Orion-LD broker.

## Features

* ARCL TCP server with password login, on port 7171 by default.
* Goal, point and route navigation on an ARIA `.map` file, with a global planner on an inflated occupancy grid and a path follower. The planner inflates walls, scan points and forbidden areas by the map plan radius on `PlanRes` cells. The plan radius is half the robot width, or the turn radius when `UseRadiusForPlan` is true. Where there is room, paths keep the map's `PlanFreeSpace` from obstacles. While driving, each arc keeps the footprint plus `SideClearanceAtSlowSpeed`/`FastSpeed` off the laser hits. A robot blocked on its path plans around what its lasers see.
* A drive base with velocity limits, acceleration ramps, emergency deceleration and a command watchdog.
* 2D lasers with seeded range noise (IR-SIM scans people and objects, a faster ray caster scans the map), and a localization score that compares the scan with the map.
* People that walk between points with a social force model (pysocialforce).
* Boxes and carts that a scenario or the control API adds and removes during a run.
* Docking, battery, robot temperature and environment sensor models. The robot temperature warms with speed and cools back to idle when parked.
* Scripted scenarios with commands, scheduled faults and checks on the ARCL output, for self tests without NuuOps.
* Fault injection: E-stop, blocked goal, failed drive, blind laser, frozen laser, forced localization score, ARCL connection faults (delay, drop, reorder, disconnect), and ArNetworking scan faults (repeated reply, late packets).
* An optional HTTP control API to pause, step, stop, inject faults, add or remove obstacles and read the run log.
* An optional writer for NGSI-LD sensor entities in Orion-LD.
* Optional MQTT telemetry over TLS: pose, status and localization score, on the topics NuuOps reads.
* Optional ArNetworking server: the laser scans in map coordinates, as the robot gives them on TCP 7272.
* An optional live view in the IR-SIM window, with keyboard driving and obstacles placed with the mouse.
* Repeatable runs: one seed per scenario, a virtual clock, and a JSON Lines run log.

## Quick start

Needs Python 3.13 and [uv](https://docs.astral.sh/uv/).

```sh
uv sync
uv run nuuops-sim --view
```

The sim loads `scenarios/idle.yaml`, opens the IR-SIM window with the map, and listens for ARCL on `127.0.0.1:7171`. The robot waits at the "Infront Of Dock" goal until a client sends a command. Press Ctrl+C to stop.

Without a display, leave out `--view`. The sim then runs headless.

To try ARCL by hand:

```sh
nc 127.0.0.1 7171
# type the password (default: nuuops), then for example:
status
goto Stage
```

## Connect NuuOps

1. Start the sim: `uv run nuuops-sim --view`.
2. Point the NuuOps ARCL connection at host `127.0.0.1`, port `7171`.
3. Use the ARCL password from `NUUOPS_SIM_ARCL_PASSWORD` (default `nuuops`).

NuuOps can then read the goals and routes from the map and send goto, patrol, stop and dock commands. The sim sends "Going to ..." and then "Arrived at ...", as the robot does.

## Documentation

New developers: read [Architecture](docs/architecture.md), [Development](docs/development.md) and [Project status and handoff](docs/handoff.md) first.

| Document                                              | Content                                                                 |
| ----------------------------------------------------- | ----------------------------------------------------------------------- |
| [Sim window and keyboard driving](docs/sim-window.md) | The `--view` window, keyboard driving, obstacles placed with the mouse. |
| [Command line](docs/command-line.md)                  | Options, environment variables, exit codes.                             |
| [ARCL interface](docs/arcl.md)                        | ARCL commands, events and `doTask`.                                     |
| [Scenarios](docs/scenarios.md)                        | Scenario files, obstacles, people, self tests.                          |
| [Faults](docs/faults.md)                              | Fault types for scenarios and the control API.                          |
| [Control API](docs/control-api.md)                    | HTTP endpoints to pause, step, stop, add faults and obstacles.          |
| [FIWARE writer](docs/fiware.md)                       | NGSI-LD entities written to Orion-LD.                                   |
| [MQTT telemetry](docs/mqtt.md)                        | Topics, payloads, local broker setup.                                   |
| [ArNetworking scan server](docs/arnetworking.md)      | Laser scans on the binary protocol of TCP 7272.                         |
| [Robot profile and maps](docs/robot-profile.md)       | Map file and robot values with their sources.                           |
| [Architecture](docs/architecture.md)                  | Tick loop, command path, layers, ports, run log, project layout.        |
| [Docker](docs/docker.md)                              | Image build, container runs, compose.                                   |
| [Development](docs/development.md)                    | Setup, the full check, the rules that CI enforces, tests, debugging.    |
| [Extending the sim](docs/extending.md)                | Files to change to add an ARCL command, fault, scenario, check, engine. |
| [Project status and handoff](docs/handoff.md)         | What works, open work, blocked items, open questions and risks.         |
| [Known limitations](docs/known-limitations.md)        | What the sim does not do, and behaviour that is assumed.                |

## Contributing

1. Open an issue that describes the problem or the change.
2. Make the change on a branch. Fix a bug test first: a failing test, then the fix.
3. Run the [full check](docs/development.md). It must pass.
4. Use [Conventional Commits](https://www.conventionalcommits.org/) messages, for example `fix(protocol): send end line for unknown map object`.
5. Open a pull request that says why the change exists.

## License

Copyright 2026 Anvik Oy. Licensed under the [Apache License, Version 2.0](LICENSE). See [NOTICE](NOTICE).
