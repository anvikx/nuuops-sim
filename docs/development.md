# Development

This page is for a developer who changes the sim. Read [Architecture](architecture.md) first, then this page, then [Extending the sim](extending.md).

## Setup

Needs Python 3.13 and [uv](https://docs.astral.sh/uv/). Docker is optional (image, FIWARE stack, MQTT broker).

```sh
uv sync
uv run pre-commit install
```

The pre-commit hooks run ruff, mypy, import-linter and the structure checker on each commit. pytest does not run in the hooks.

## The full check

CI (`.github/workflows/ci.yml`) runs these commands. All of them must pass before a change is done:

```sh
uv run ruff format --check
uv run ruff check
uv run mypy
uv run lint-imports
uv run python tools/check_structure.py src/nuuops_sim
uv run pytest
```

CI also builds the Docker image and runs the `goto-arrive` self test in the container.

## Rules that the check enforces

The tools enforce these rules. Know them before you write code, because each one stops CI.

### Repeatable runs (ruff banned APIs)

A run with the same scenario and seed must give the same result. So sim code must not use these APIs:

| Banned                                                 | Use instead                                                 |
| ------------------------------------------------------ | ----------------------------------------------------------- |
| `random`, `numpy.random`                               | A numpy `Generator` from `SeedSource.random_for(component)` |
| `time.time`, `time.monotonic`, `datetime.datetime.now` | `SimClock` (virtual time, integer microseconds)             |
| `time.sleep`                                           | The `Pacer`. Sim logic never sleeps.                        |

`pyproject.toml` lets `runtime/sim_clock.py`, `runtime/real_time_pacer.py`, `runtime/seed_source.py`, `engine/` and `protocol/paho_mqtt_connection.py` use these APIs. `app/wall_clock.py` uses `datetime.now` with a `# noqa`, for the MQTT `upd` wall time stamp. To name the numpy `Generator` type, import `numpy.random` with `# noqa: TID251`. Do not add other exceptions.

### Isolation of third party packages

* Only `engine/` imports `irsim`. ruff and import-linter both check this.
* Only `protocol/paho_mqtt_connection.py` imports `paho`. Other code uses the `MqttConnection` port.

### Layers (import-linter)

A layer imports only the layers below it. See the layer table in [Architecture](architecture.md#layers). There are also these contracts:

* `protocol` does not import `service`, `engine` or `runtime`. It reaches the robot through the ports in `port/`.
* The laser sensor and the laser noise model do not import the path follower or the global planner.

### Structure rules (`tools/check_structure.py`)

| Code  | Rule                                                                                                           |
| ----- | -------------------------------------------------------------------------------------------------------------- |
| NS001 | One top level class per module.                                                                                |
| NS002 | No nested classes, in a class or in a function.                                                                |
| NS003 | A function or method name has at most 29 characters (`max-function-name` in `pyproject.toml`). Dunder names are not checked. |
| NS004 | No static utility classes. Use module functions.                                                               |
| NS005 | Each package `__init__.py` defines `__all__`.                                                                  |
| NS006 | The module name is the snake case of its class name (`NavigationController` is in `navigation_controller.py`). |

### Lint and types

* mypy runs in strict mode, with `warn_unreachable` and `disallow_any_explicit`.
* Size limits: at most 6 arguments, 10 branches, 6 returns, 40 statements and 3 nested blocks per function. Cyclomatic complexity is at most 10.
* No boolean parameters (`FBT`). Use an enum.
* No relative imports. No `print` (log through `logging`). No commented out code.
* Line length is 100.

## Conventions that the tools do not check

* A name states its meaning and its unit: `heading_deg`, `velocity_x_mm_s`, `stamp_us`. Do not use abbreviations or single letters, except in very short loops.
* Units: millimetres, degrees, and integer microseconds for time. Convert to metres and radians only at the edge of a library that needs them: IR-SIM in `engine/` (see `engine/ir_sim_units.py`) and pysocialforce in `service/people_model.py`.
* Config models use pydantic. They are in `config/`, and `api/` uses a pydantic `TypeAdapter` to read request bodies. mypy `disallow_any_explicit` is off for `nuuops_sim.config.*` only, because pydantic `BaseModel` uses `Any`.
* Model objects are immutable value objects.
* `app/` is the composition root. It is the only code that builds objects. Other code gets its dependencies as constructor arguments.
* Each robot number in the profile has a source tag. Do not add a number without a source. Use `assumed` when no robot source has it, and add the behaviour to [Known limitations](known-limitations.md). See [Robot profile and maps](robot-profile.md).
* Fix a bug test first: write a test that fails, then the fix.

## Tests

`uv run pytest` runs all tests with branch coverage. The broker test skips itself when `NUUOPS_SIM_MQTT_TEST_URL` is not set. Coverage must stay at 85% or more.

| Folder            | Content                                                                                                    |
| ----------------- | ---------------------------------------------------------------------------------------------------------- |
| `tests/unit/`     | Unit tests, one folder per package. `tests/unit/port/port_fakes.py` has fakes for the ports.               |
| `tests/protocol/` | ARCL, MQTT and NGSI-LD tests. `arcl_rig.py` runs a real ARCL server on loopback with a scripted TCP client. |
| `tests/api/`      | Control API tests, with a fake target and an end to end run.                                               |
| `tests/contract/` | Tests that every `SimEnginePort` adapter must pass. See [Extending the sim](extending.md#engine-adapter).  |
| `tests/broker/`   | Round trip with a real Mosquitto. Marker `broker`. See [MQTT telemetry](mqtt.md).                          |
| `tests/golden/`   | Empty. Reserved for ARCL logs recorded on the robot.                                                       |

Useful helpers in `tests/unit/service/`: `navigation_rig.py` (navigation on a kinematic engine), `fake_sim_engine.py`, `kinematic_sim_engine.py` and `corridor_scene.py`.

Write timing tests with the best of N runs, not the mean. Machine load only adds time.

To run one folder or one test without the coverage gate:

```sh
uv run pytest tests/unit/service/test_global_planner.py --no-cov
```

## Debugging a run

* `--log-level DEBUG` adds ARCL status polls and replies to stderr.
* `--mode free_run` runs a scenario as fast as possible. The exit code gives the check result.
* `--control-port 8080 --start-paused` starts a paused run. Then `POST /step` runs one tick at a time and `GET /log` reads the run log. See [Control API](control-api.md).
* The run log (`runs/<scenario>.jsonl`) has the robot pose of each tick. See [Run log](architecture.md#run-log).

## Code facts that can surprise you

These facts are in the code. Read them before you change the related part.

* `pyproject.toml` pins `ir-sim` to `2.12.0`, because the engine reads private IR-SIM fields (for example the `_mpl_*` key handler ids in `engine/ir_sim_scene_builder.py`). Read those fields again after each IR-SIM upgrade.
* pysocialforce sets the root logger to DEBUG on import, and opens `file.log` in the current folder. `main` calls `_reset_logging()` first. Keep that call first.
* pysocialforce samples a wall with `int(length_m * 10)` points, so short walls disappear. `PeopleModel` sets the points itself, at least two for each wall.
* The map point cell size has one source: `model.MAP_POINT_CELL_MM` (100 mm). Measure the tick time after a change.
* IR-SIM scans only people and objects. `StaticMapRayCaster` scans the map, and `IRSimEngine` keeps the shorter range of the two for each beam. This is about 20 times faster than an IR-SIM scan of the full map. The app passes the caster to `IRSimSceneBuilder`. Without a caster, IR-SIM scans everything, and the tests use that scan as the reference. The engine sets `unobstructed` on map objects and changes `range_data` of each lidar in place, because the window draws the beams from it. It also reads `lidar_origin` and `angle_list`. A laser inside a wall reads 0 on every beam.
* Each pacer path awaits, also with zero delay. A tick that is slower than its period otherwise stops the ARCL and control servers from running.
* To stop inside a given distance, use `service/tick_braking.tick_braking_speed`. Plain `sqrt(2 a d)` overshoots by one tick of travel.
* `STRICT_MODEL_CONFIG` sets `allow_inf_nan=False`, because `json.loads` reads `Infinity` and pydantic `gt=0` accepts it.
