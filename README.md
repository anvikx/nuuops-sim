# nuuops-sim

A simulated Omron LD-90 mobile robot that speaks ARCL over TCP. NuuOps (or any ARCL client) connects to it and controls it the same way as the real robot.

The simulator loads a real MobilePlanner map, plans and follows paths, simulates the drive base, lasers and localization score, moves people with a social force model, and sends the ARCL replies and events that the robot sends. It can also write sensor entities to a FIWARE Orion-LD broker.

## Contents

* [Features](#features)
* [Quick start](#quick-start)
* [Connect NuuOps](#connect-nuuops)
* [Sim window and keyboard driving](#sim-window-and-keyboard-driving)
* [Command line](#command-line)
* [ARCL interface](#arcl-interface)
* [Scenarios](#scenarios)
* [Faults](#faults)
* [Control API](#control-api)
* [FIWARE writer](#fiware-writer)
* [MQTT telemetry](#mqtt-telemetry)
* [Robot profile and maps](#robot-profile-and-maps)
* [Architecture](#architecture)
* [Docker](#docker)
* [Development](#development)
* [Project layout](#project-layout)
* [Known limitations](#known-limitations)
* [Contributing](#contributing)
* [License](#license)

## Features

* ARCL TCP server with password login, on port 7171 by default.
* Goal, point and route navigation on an ARIA `.map` file, with a global planner on an inflated occupancy grid and a path follower. Walls, scan points and forbidden areas are inflated by the map plan radius (half the robot width, or the turn radius when `UseRadiusForPlan` is true) on `PlanRes` cells, and paths keep the map's `PlanFreeSpace` from obstacles where there is room. While driving, each arc keeps the footprint plus `SideClearanceAtSlowSpeed`/`FastSpeed` off the laser hits. A robot blocked on its path plans around what its lasers see.
* A drive base with velocity limits, acceleration ramps, emergency deceleration and a command watchdog.
* 2D lasers ray cast in IR-SIM with seeded range noise, and a localization score that compares the scan with the map.
* People that walk between points with a social force model (pysocialforce).
* Boxes and carts that a scenario or the control API adds and removes during a run.
* Docking, battery, robot temperature and environment sensor models. The robot temperature warms with speed and cools back to idle when parked.
* Scripted scenarios with commands, scheduled faults and checks on the ARCL output, for self tests without NuuOps.
* Fault injection: E-stop, blocked goal, failed drive, blind laser, forced localization score, and ARCL connection faults (delay, drop, reorder, disconnect).
* An optional HTTP control API to pause, step, stop, inject faults, add or remove obstacles and read the run log.
* An optional writer for NGSI-LD sensor entities in Orion-LD.
* Optional MQTT telemetry over TLS: pose, status and localization score, on the topics NuuOps reads.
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

## Sim window and keyboard driving

`--view` opens the IR-SIM window and redraws it every tick. It shows:

* map walls (lines) and scan points (dots)
* forbidden areas (red)
* goals (blue stars) and docks (green squares), with their names
* the robot, its laser rays, the people, boxes and carts
* the robot trail (gray), the last 5 minutes of travel (set with `--trail-minutes`)
* the planned path of the running goto, point goto or patrol leg (orange dashes)

Closing the window ends the run, the same as `SIGTERM`: the servers stop, the run log closes, and the sim prints the check summary.

The window needs a display, so it does not work in Docker. On the robomo map one redraw takes about 94 ms with the Agg renderer, close to the 100 ms tick, so a slow machine can fall behind real time. The trail length has no measurable effect on this time.

When no goto, point goto or patrol runs, you can drive the robot from the keyboard. Click the window first so it gets the key presses.

| Key | Action |
| --- | --- |
| W or Up | Forward |
| S or Down | Reverse |
| A or Left | Turn left |
| D or Right | Turn right |

* Hold a key to drive. Release it and the robot stops.
* The speed is half the profile maximum. Opposite keys cancel out.
* Forward driving stops short of anything the lasers see, with the same stopping distance as route driving. Reverse has no such stop, because the lasers face forward.
* Driving away from the dock ends docking: the robot reports Undocked and stops charging.
* While a goto, point goto or patrol runs, the keys do nothing, so a NuuOps command takes control. Send `stop` to get control back early.
* Keyboard driving sends no ARCL event. NuuOps sees the new pose in `status`.

### Placing obstacles with the mouse

The buttons under the map put obstacles into the running world. Click a button (it turns gold), then click the map.

| Button | Map clicks | Obstacle |
| --- | --- | --- |
| Add box | 1 | A 600 x 600 mm box that stays there. |
| Add person | 1 | A person without a goal, who wanders. |
| Add cart | 2: start and end | A 600 x 400 mm cart that drives from start to end and back at 300 mm/s. |

* Each button places one obstacle. Click it again for the next one.
* Click a gold button again to cancel.
* Clicks while the toolbar pans or zooms place nothing.
* The ids are `box-clicked-1`, `person-clicked-2` and so on. Remove an obstacle with `DELETE /obstacles?id=<id>` on the control API.
* The sim does not check the place: a box on a wall or on the robot is accepted.
* The other window keys (save, quit, zoom, and IR-SIM pause and reset) are off, so they cannot change the world behind the sim clock.

## Command line

```text
uv run nuuops-sim [options]
```

| Option | Default | Description |
| --- | --- | --- |
| `--scenario PATH` | `<root>/scenarios/idle.yaml` | Scenario YAML file. |
| `--mode {real_time,free_run}` | `real_time` | `real_time` paces ticks to the wall clock. `free_run` runs ticks as fast as possible. |
| `--log-level LEVEL` | `INFO` | Sim log lines on stderr. `INFO` shows ARCL connects, commands and robot events. `DEBUG` adds status polls and replies. Libraries stay at `WARNING`. |
| `--arcl-host HOST` | `127.0.0.1` | ARCL listen address. |
| `--arcl-port PORT` | `7171` | ARCL listen port. |
| `--run-log PATH` | `runs/<scenario>.jsonl` | Run log file. |
| `--orion-url URL` | off | Turns on the Orion-LD writer. |
| `--mqtt-url URL` | off | Turns on MQTT telemetry, `mqtts://host[:port]`. Port 8883 by default. |
| `--mqtt-ca-file PATH` | `<root>/docker/mqtt/secrets/ca.crt` | CA that signed the broker certificate. |
| `--control-port PORT` | off | Turns on the HTTP control API. |
| `--control-host HOST` | `127.0.0.1` | Control API listen address. |
| `--start-paused` | off | Starts with the tick loop paused. |
| `--view` | off | Opens the IR-SIM window. |
| `--trail-minutes MINUTES` | `5` | How much robot travel the window trail shows. |
| `--root PATH` | current directory | Folder that holds `profiles/`, `maps/`, `scenarios/` and `runs/`. |

| Environment variable | Default | Description |
| --- | --- | --- |
| `NUUOPS_SIM_ARCL_PASSWORD` | `nuuops` | ARCL login password. Set it whenever the port is reachable from other machines. |
| `NUUOPS_SIM_MQTT_USERNAME` | none | MQTT login. Needed with `--mqtt-url`. |
| `NUUOPS_SIM_MQTT_PASSWORD` | none | MQTT password. Needed with `--mqtt-url`. Never a CLI argument, because `ps` shows arguments. |

To keep the passwords in a file, copy `.env.example` to `.env`, set the values and run `chmod 600 .env`. git and Docker ignore `.env`. uv loads it, and a variable set in the shell takes precedence:

```sh
uv run --env-file .env nuuops-sim --mqtt-url mqtts://127.0.0.1:8883
```

Exit codes:

| Code | Meaning |
| --- | --- |
| 0 | The run ended and every check passed. |
| 1 | At least one check failed. |
| 2 | The sim could not start: bad scenario, profile or map, a bad `--mqtt-url`, a missing MQTT login or CA file, or an OS error such as a port in use. |
| 130 | Stopped with Ctrl+C. |

## ARCL interface

Each client must send the password first. Command words are case insensitive.

| Command | Description |
| --- | --- |
| `goto <goal name>` | Drive to a map goal. The rest of the line is the goal name, for example `goto Lab Entrance`. |
| `gotoPoint <x_mm> <y_mm> <heading_deg>` | Drive to a map point. |
| `patrol <route>` | Drive a map route and repeat it. A name with spaces may be in double quotes. |
| `patrolOnce <route>` | Drive a map route once. |
| `doTask <task> <value>` | Run one task. See [doTask](#dotask). |
| `stop` | Stop the robot. |
| `dock` | Drive to the dock and charge. |
| `undock` | Drive straight forward off the dock for 3 s, on the docked heading. Only a docked robot undocks. |
| `queryDockStatus` | One `DockingState:` line: docking, forced and charge state. |
| `status` | Status, battery, localization score, pose and temperature. |
| `oneLineStatus` | The status on one line. |
| `getGoals` | List the map goals. |
| `getRoutes` | List the map routes. |
| `queryMotors` | Motor state. |
| `faultsGet` | Active faults. |
| `mapObjectInfo <name>` | Details of one map object. A name with spaces may be in double quotes. |

Navigation events (for example "Going to Stage", "Arrived at Stage", "Interrupted: Going to Stage") go to the connected clients.

### doTask

| Task | Value | Example |
| --- | --- | --- |
| `move` | Distance in mm, straight. A whole number, not 0. A negative distance backs up. | `doTask move 1000` |
| `setHeading` | Map heading in degrees, -180 to 180. | `doTask setHeading 90` |
| `deltaHeading` | Turn in degrees, positive is counterclockwise. No limit, so 450 turns 450 degrees. | `doTask deltaHeading -30` |

The robot sends `Will do task move 1000`, then `Doing task move 1000`, and at the end `Completed doing task move 1000`. A new task, `stop`, `goto` or the E-stop interrupts the task with `Interrupted: Doing task move 1000`.

`move` uses the values of the robot task list from the profile: 400 mm/s, 200 mm front clearance and 50 mm side clearance. It does not drive around an obstacle. It stops at the front clearance, waits 2 s (`task_blocked_fail_s`) and fails with `Failed doing task move 1000`.

`move` with a negative distance backs up at `task_reverse_speed_mm_s`. The lasers face forward, so nothing behind the robot is seen. Only the static map stops it: it stops 200 mm (the front clearance) before a map wall or point inside the footprint width plus the side clearance, waits 2 s and fails. A box, cart or person behind the robot is not seen. The reverse speed (taken as TransNegVelMax, 210 mm/s) and the 200 mm behind are assumed, no reverse task was read on the robot.

A turn does not stop on the exact heading, as a real robot does not. It ends at a random error inside the map `GoalAngleTol`, on either side of the target. The run seed sets the draws, so a run with the same seed ends on the same headings. The uniform spread is assumed, no robot reading gives it.

An unknown task or a bad value gives two lines, for example `CommandError: doTask zz` and `CommandErrorDescription: There was no task with name zz`.

## Scenarios

A scenario is a YAML file that sets up one run. All fields are checked when the file loads, and unknown fields are an error. This is `scenarios/stop-interrupts-goto.yaml`:

```yaml
name: stop-interrupts-goto
seed: 2                         # seeds every random source, so a run is repeatable
map_name: robomo                # loads maps/robomo.map
robot_profile_name: ld90-nuusku # loads profiles/ld90-nuusku.yaml
start_pose: {x_mm: 10320, y_mm: 4273, heading_deg: 0}
people:
  - id: person-1
    start: {x_mm: 12000, y_mm: 4400}
    goal: {x_mm: 9000, y_mm: 4300}
faults:
  - at_s: 5
    body: {type: force_localization_score, score: 0.2, hold_s: 3}
commands:                       # ARCL lines the scenario sends itself
  - {at_s: 0, line: "goto Lab Entrance"}
  - {at_s: 3, line: "stop"}
checks:
  - type: arcl_lines_in_order
    lines: ["Going to Lab Entrance", "Interrupted: Going to Lab Entrance"]
    within_s: 60
```

* `people`, `obstacles`, `faults`, `commands` and `checks` can be empty.
* `arcl_lines_in_order` passes when the lines come in this order within `within_s` seconds of virtual time.
* A run ends when every check has a result. A scenario with no checks runs until stopped. This is how `idle.yaml` waits for NuuOps.

Shipped scenarios:

| File | Purpose |
| --- | --- |
| `scenarios/idle.yaml` | Default. The robot waits in front of the dock for ARCL commands. |
| `scenarios/goto-arrive.yaml` | Drives from "Infront Of Dock" to Stage and checks the arrival. |
| `scenarios/obstacles-block-path.yaml` | A box blocks the path until 8 s, then a cart crosses it. |
| `scenarios/people-cross-path.yaml` | Five people walk across the robot's path. |
| `scenarios/reroute-around-box.yaml` | A box stands on the path to Stage. The robot plans around it and arrives. |
| `scenarios/stop-interrupts-goto.yaml` | A stop cuts a goto while it drives. |

### Obstacles

`obstacles` adds a box, a person or a cart at `at_s`, and removes it at `until_s` if you give it. Each `body` has a `type` and an `id`. Ids must be unique over `people` and `obstacles`.

| Type | Fields |
| --- | --- |
| `box` | `pose` (centre and heading), `length_mm` (along the heading), `width_mm`. Does not move. |
| `person` | `start`, optional `goal`, optional `group`. The same fields as an item in `people`. |
| `cart` | `path` (2 or more points), `speed_mm_s`, `length_mm`, `width_mm`, `path_end` (`stop` or `loop`, default `stop`). |

```yaml
obstacles:
  - at_s: 0
    until_s: 8
    body: {type: box, id: box-1, pose: {x_mm: 11300, y_mm: 4300, heading_deg: 90}, length_mm: 1200, width_mm: 400}
  - at_s: 7
    body:
      type: cart
      id: cart-1
      path: [{x_mm: 12600, y_mm: 5300}, {x_mm: 12600, y_mm: 3300}]
      speed_mm_s: 300
      length_mm: 600
      width_mm: 400
```

People walk around boxes. Carts drive their path and do not avoid the robot, people or boxes.

A person without `goal` wanders. It walks to a random point that it can see in a straight line, 1 m to 10 m away, with room to stand and outside forbidden areas. It picks the next point when it arrives, or after 25 s on one point (for example when a box or a crowd holds it up). A wanderer cannot have a `group`. The walking speed range (0.8 m/s to 1.4 m/s) is a placeholder until recorded data exists.

People avoid map walls, boxes and other people. They do not avoid the robot or carts.

The robot stops in front of an obstacle on its path. When the path stays blocked for 1 s, the robot plans a new path around the laser hits, and tries again each second while it stays blocked. These plans do not reset the map failure rules: a robot that makes no progress for `SecsToFail` replans, and fails after `NumTimesToReplan` such replans.

A self test in free run mode exits with the check result:

```sh
uv run nuuops-sim --scenario scenarios/goto-arrive.yaml --mode free_run
```

## Faults

Faults come from a scenario (`faults`, with `at_s`) or from `POST /faults` on the control API. Each fault body has a `type`.

| Type | Fields |
| --- | --- |
| `raise_estop` | `hold_s` |
| `block_goal` | `goal_name` |
| `fail_next_drive` | none |
| `blind_laser` | `laser_name`, `hold_s` |
| `force_localization_score` | `score` (0 to 1), `hold_s` |
| `delay_output` | `delay_ms`, `duration_s` |
| `drop_next_lines` | `count` |
| `reorder_next_lines` | `count` (at least 2) |
| `drop_connection` | none |
| `stall_telemetry` | `hold_s`. Sends no MQTT message for that time. Needs `--mqtt-url`. |
| `step_back_clock` | `step_ms`. Moves the MQTT `upd` clock back. Needs `--mqtt-url`. |

Without `--mqtt-url`, an MQTT fault is logged and ignored, so the rest of the scenario still runs.

`faultsGet` lists the active robot faults as `Kind:subject`, for example `LaserBlind:<laser name>`.

## Control API

Start it with `--control-port`. It has no authentication, so keep it on loopback (the default host).

| Method and path | Description |
| --- | --- |
| `GET /status` | Scenario, mode, `running` or `paused`, tick count, virtual time, check results. |
| `POST /pause` | Pause the tick loop. |
| `POST /resume` | Resume the tick loop. |
| `POST /step` | Run one tick. Needs a paused run, else `409`. |
| `POST /stop` | End the run. |
| `POST /faults` | Queue a fault (JSON body). Returns `202`, `400` for bad JSON, or `422` for an invalid fault. |
| `POST /obstacles` | Add an obstacle now. The body is an obstacle `body` from the scenario, for example `{"type": "box", "id": "box-2", ...}`. Returns `201`, `400` for bad JSON, `409` if the id is in use, or `422` for an invalid obstacle. |
| `DELETE /obstacles?id=ID` | Remove an obstacle or a person. Returns `200`, `400` without exactly one `id`, or `404` for an unknown id. |
| `GET /log?after_line=N` | Up to 200 run log records after line `N`, and `next_after_line` for the next page. |

## FIWARE writer

With `--orion-url`, the sim writes NGSI-LD entities to Orion-LD every 5 s of virtual time, through the batch upsert endpoint. A failed request is logged, and the next period tries again.

Entities:

* `urn:ngsi-ld:Nuusku:001`
* `urn:ngsi-ld:Robot:LD-90:001`
* `urn:ngsi-ld:AirQualitySensor:GMW87:001`
* `urn:ngsi-ld:AirQualitySensor:SEN5X_SCD41:001`
* `urn:ngsi-ld:Microphone:SP22:001`

`docker/compose.yaml` starts a local FIWARE stack: Orion-LD, MongoDB, a JSON-LD context server, QuantumLeap, CrateDB, and a one shot job that creates the QuantumLeap subscription. The Orion-LD and QuantumLeap images are amd64 only.

## MQTT telemetry

With `--mqtt-url`, the sim publishes the robot telemetry to an MQTT broker over TLS, with a username and password, like the robot. Publishing runs on the paho network thread, so the tick loop never waits on the broker, and a run gives the same result with or without MQTT.

| Topic | Payload | When |
| --- | --- | --- |
| `itk/dt/robot/status` | `upd`, `status`, `state_of_charge`, `temperature` (`-127` when absent) | Every 0.2 s |
| `itk/dt/robot/pose` | `upd`, `x`, `y` (mm), `th` (degrees) | Every 0.13 s while the robot moves, at once when a move starts, and once when it ends |
| `itk/dt/dataStore/value/LaserLocalizationScore` | `upd`, `value` (percent as text, for example `"47"`) | At the interval a client asks for on `itk/cmd/dataStore/subscribe/req/LaserLocalizationScore` |

`upd` is wall time in epoch ms, and it rises on each topic. The rates, the status words and the score format are assumed until they are recorded from the robot broker.

Local broker, one time setup (needs Docker and OpenSSL 3 or later. macOS ships LibreSSL, so use `brew install openssl`):

```sh
NUUOPS_SIM_MQTT_USERNAME=sim NUUOPS_SIM_MQTT_PASSWORD='<password>' docker/mqtt/make-secrets.sh
docker compose -f docker/compose.yaml --profile mqtt up -d mosquitto
```

Stop it with `docker compose -f docker/compose.yaml --profile mqtt down`. Without `--profile mqtt`, `down` leaves the broker running.

The script writes a CA, a server certificate (SANs `127.0.0.1`, `localhost`, `mosquitto`) and the password file to `docker/mqtt/secrets/`, which git ignores. It deletes the CA key after it signs, because the broker mounts that folder. For a new certificate, delete the folder and run the script again. The broker listens on `127.0.0.1:8883` only. Set `NUUOPS_SIM_MQTT_PORT` when 8883 is taken, for example by an ssh tunnel to the robot.

```sh
NUUOPS_SIM_MQTT_USERNAME=sim NUUOPS_SIM_MQTT_PASSWORD='<password>' \
  uv run nuuops-sim --mqtt-url mqtts://127.0.0.1:8883
```

NuuOps connects with `MQTT_HOST=127.0.0.1`, `MQTT_PORT=8883`, the same `MQTT_USERNAME` and `MQTT_PASSWORD`, and `MQTT_TRUST_SELF_SIGNED=true`.

NuuOps asks for the localization score once, when it connects, and the request is not retained. After a sim restart, restart NuuOps (or the broker) so it asks again. The sim ignores an interval below 100 ms. On shutdown the sim waits at most 2 s for the MQTT thread.

Broker round trip test, with the broker up:

```sh
NUUOPS_SIM_MQTT_TEST_URL=mqtts://127.0.0.1:8883 NUUOPS_SIM_MQTT_USERNAME=sim \
  NUUOPS_SIM_MQTT_PASSWORD='<password>' uv run pytest -m broker tests/broker --no-cov
```

## Robot profile and maps

* `maps/robomo.map` is an ARIA map from MobilePlanner. The sim reads walls, scan points, goals, routes, docks and forbidden areas from it.
* `profiles/ld90-nuusku.yaml` holds the robot numbers. Each value has a source tag:
  * `map`: read from a `ConfigParam` line of the map.
  * `from_robot` or `from_record`: taken from the robot or from recorded data.
  * `assumed`: no robot source has it yet.
  * `unknown`: not known.

To add a map or a robot, put the files in `maps/` and `profiles/` and name them in a scenario.

## Architecture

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

| Layer | Role |
| --- | --- |
| `app` | Composition root and CLI. The only place that builds objects. |
| `api` | HTTP control API. |
| `scenario`, `runtime` | Scenario runner and checks. Tick loop, clock, pacer, seeds. |
| `protocol` | ARCL server, parser, formatter. NGSI-LD writer. Reaches the robot only through ports. |
| `service`, `engine` | Robot models. The IR-SIM adapter, the only code that imports IR-SIM. |
| `importer`, `config`, `log` | Map importer, YAML config, run log. |
| `port` | Abstract interfaces between layers. |
| `event` | Navigation events. |
| `model` | Immutable value objects. |

Repeatable runs: sim code does not use wall time, `time.sleep` or global random. Ruff bans these APIs. Every random source comes from the scenario seed, and the clock is virtual.

## Docker

```sh
docker build -t nuuops-sim:0.1.0 .

# Real time run, ARCL on localhost:7171
docker run --rm -p 7171:7171 -e NUUOPS_SIM_ARCL_PASSWORD=change-me \
  -v nuuops-runs:/app/runs nuuops-sim:0.1.0 --arcl-host 0.0.0.0 \
  --scenario scenarios/goto-arrive.yaml

# Self test, exits 0 when every check passes
docker run --rm nuuops-sim:0.1.0 --scenario scenarios/goto-arrive.yaml --mode free_run

# Simulator beside the FIWARE services
docker compose -f docker/compose.yaml up sim
```

* The default command is `--arcl-host 0.0.0.0 --scenario scenarios/goto-arrive.yaml`. When you replace the command, give `--arcl-host 0.0.0.0` again, or the server listens on the container loopback only.
* Set `NUUOPS_SIM_ARCL_PASSWORD` whenever the port leaves your machine.
* Run logs go to `/app/runs` (a volume). Profiles, maps and scenarios are in the image.
* `--view` does not work in the container, because it has no display.

## Development

```sh
uv sync
uv run pre-commit install
```

The full check, as in CI:

```sh
uv run ruff format --check
uv run ruff check
uv run mypy
uv run lint-imports
uv run python tools/check_structure.py src/nuuops_sim
uv run pytest
```

* `ruff`: format and lint, with banned APIs for repeatable runs.
* `mypy`: strict mode.
* `lint-imports`: the layer contracts.
* `tools/check_structure.py`: structure rules, for example function names of at most 29 characters.
* `pytest`: at least 85% coverage.

CI (`.github/workflows/ci.yml`) runs these checks, builds the image, and runs the `goto-arrive` self test in the container.

## Project layout

```text
src/nuuops_sim/   simulator package (see Architecture)
tests/unit/       unit tests, one folder per package
scenarios/        scenario YAML files
profiles/         robot profiles
maps/             ARIA map files
docker/           compose file, JSON-LD context, QuantumLeap subscription
tools/            structure checker
runs/             run logs (made at run time)
```

## Known limitations

* Only the ARCL commands in the table above exist.
* `mapObjectInfo` with an unknown name sends no end line.
* `doTask` has only `move`, `setHeading` and `deltaHeading`. `move` does not check forbidden areas.
* A reverse `move` is assumed: speed, clearance behind and the map stop. It does not see boxes, carts or people behind the robot.
* The `Failed doing task` line is assumed. No failed task was read on the robot.
* `Will do task` comes as an event after the `Interrupted:` line of the task it replaces. On the robot it is a direct reply to the command.
* There is one check type, `arcl_lines_in_order`.
* No endpoint lists the obstacles, and the run log does not record them.
* Carts do not avoid anything. A cart can drive through the robot.
* The robot plans around an obstacle only after it stops in front of it, not when it first sees it. The 1 s delay is assumed, not measured on the robot.
* Some profile values are `assumed`, for example laser range noise. They are not measured on the robot.
* In the window, a key held while the window loses focus keeps driving until you press and release it again. Matplotlib has no focus lost event.

## Contributing

1. Open an issue that describes the problem or the change.
2. Make the change on a branch. Fix a bug test first: a failing test, then the fix.
3. Run the full check. It must pass.
4. Use [Conventional Commits](https://www.conventionalcommits.org/) messages, for example `fix(protocol): send end line for unknown map object`.
5. Open a pull request that says why the change exists.

## License

Copyright 2026 Anvik Oy. Licensed under the [Apache License, Version 2.0](LICENSE). See [NOTICE](NOTICE).
