# Extending the sim

Each recipe lists the files to change, in order. Read [Architecture](architecture.md) and [Development](development.md) first. Each new module holds one class and has the snake case name of that class (rules NS001 and NS006). When a package exports the class, add it to `__all__` in the package `__init__.py`.

The sim must act like the real robot. Take each ARCL line format, rate and number from a robot recording or from the Omron documentation. If no source has it, mark it as assumed and add it to [Known limitations](known-limitations.md).

## ARCL command

Example: a command `foo` without arguments that answers with status lines.

1. `protocol/command_words.py`: add `FOO = "foo"` (lower case) and add it to `ALL`. `ALL` is the command list that the session sends after login.
2. `protocol/foo_command.py`: a frozen dataclass with `command_text`, plus the parsed arguments.
3. `protocol/arcl_command.py`: add the class to the `ArclCommand` union.
4. `protocol/arcl_command_parser.py`: add a builder to `_builders`. For a command without arguments, use `self._no_argument(FooCommand)`. A builder never raises. It returns `MalformedCommand` for bad arguments.
5. `protocol/arcl_command_executor.py`: add the class to the `_QueryCommand` or `_MotionCommand` alias, and add a case in `_answer_query` or `_start_motion`. mypy fails on `assert_never` until each union member has a case.
6. `protocol/arcl_line_formatter.py`: add the method that makes the reply lines.
7. If the command needs robot state that no port gives, add a method to the port in `port/` and implement it in `service/`. Also implement it in the fakes in `tests/unit/port/port_fakes.py`. `protocol` must not import `service`.
8. Tests in `tests/protocol/`: a parser test, an executor test, and a test through `arcl_rig.py` for the line format.
9. Docs: add a row to [ARCL interface](arcl.md). If [Known limitations](known-limitations.md) lists the command, remove it there.

A `doTask` task is a smaller change. Add the task word to `command_words.py` (`TASK_*`), a builder to `_task_builders` in the parser, a task class in `model/` (see `model/move_task.py`), the class in the `RobotTask` union (`model/robot_task.py`), and the run in `service/TaskDriver`.

## Fault

Example: a fault `dim_lasers` with `hold_s`.

1. `config/dim_lasers_fault.py`: a pydantic model with `model_config = STRICT_MODEL_CONFIG`, `type: Literal["dim_lasers"]` and the fields. Copy `config/blind_laser_fault.py`.
2. `config/fault_body.py`: add the class to the `FaultBody` union. Scenarios and `POST /faults` then accept it.
3. `scenario/scenario_runner.py`: add the class to the case in `_apply`, and to the union type of the helper for the fault target (`_apply_sensor`, `_apply_navigation`, `_apply_arcl`, `_apply_mqtt` or `_apply_arnet`). Add a case in that helper.
4. The fault target port in `port/` (`SensorFaultTarget` in this example): add the abstract method. Implement it in the class that owns the state (`service/RobotSensors` in this example). Also implement it in the test fakes of that port, for example in `tests/unit/scenario/test_scenario_runner.py`.
5. If `faultsGet` must list the fault, add a name to `model/fault_names.py`. A name has no spaces and no double quotes, because NuuOps reads it as one token.
6. Tests: a config test for the fields, a scenario runner test, and a test of the effect in the target.
7. Docs: add a row to [Faults](faults.md).

## Scenario

1. Copy a file in `scenarios/`. Give it a new `name` and a fixed `seed`.
2. Find coordinates in `maps/robomo.map`. Goals, docks and forbidden areas are `Cairn:` lines. Cite the map line in a comment, as the shipped scenarios do.
3. Run it until it passes: `uv run nuuops-sim --scenario scenarios/<file>.yaml --mode free_run`. Add `--view` to watch it.
4. Add a row to the table in [Scenarios](scenarios.md).

A detour needs open floor. On the robomo map the corridor near y 3520 to 5100 is too narrow. The path from the dock to Stage has about 4 m free on the west side.

## Check type

There is one check type, `arcl_lines_in_order`. A new type needs:

1. `config/<name>_check.py`: a pydantic model with a `type` literal. Copy `config/arcl_lines_in_order_check.py`.
2. `config/scenario_spec.py`: `checks` holds only `ArclLinesInOrderCheck` now. Change it to a union with `Field(discriminator="type")`, as `FaultBody` does.
3. `scenario/<name>_evaluator.py`: a subclass of `CheckEvaluator`. `evaluate(now_us)` returns `None` while the result is open, and a `CheckOutcome` when it is known.
4. `app/sim_application.py`, `_build_scenario`: build the evaluator for each check of the new type. A check that reads ARCL lines must also get them from the server and from the `ScriptedWireTap`.
5. Tests in `tests/unit/scenario/` and `tests/unit/config/`. Docs in [Scenarios](scenarios.md).

## ArNetworking request

Example: serve `Laser_1Cumulative`. Take the number, the texts and the payload layout from a capture of the robot. Do not invent them.

1. `protocol/arnet_catalog.py`: add an `ArnetCatalogEntry` to `SERVED_ENTRIES` with the number, name, description, argument and return texts, group and flags of the robot.
2. `protocol/<name>_handler.py`: a class with a `name` property (the catalog name) and `reply_payload()`. Make the payload with `ArnetPayloadWriter`. Read robot state only through a port. Copy `protocol/laser_current_handler.py`.
3. `app/sim_application.py`, `_build_arnet_server`: add the handler to the list. The server refuses a handler list that does not match the catalog one to one.
4. Tests in `tests/protocol/`: the payload bytes against the capture, and one request through `arnet_rig.py`.
5. Docs: add a row to [ArNetworking scan server](arnetworking.md) and update [Known limitations](known-limitations.md#arnetworking).

## Robot profile or map

Put the files in `profiles/` and `maps/` and name them in a scenario (`robot_profile_name`, `map_name`). For each profile value, give a source tag. For a `map` source, name the `ConfigParam` as `"Parent/Name"`. See [Robot profile and maps](robot-profile.md).

## Engine adapter

`engine/IRSimEngine` is the only adapter of `SimEnginePort`.

1. Put the new adapter in `engine/`. Only `engine/` may import the physics package. Add the package to the ruff banned APIs and to the import-linter contract in `pyproject.toml`.
2. Add one line to `ENGINE_ADAPTERS` in `tests/contract/conftest.py`. The adapter then runs every contract test.
3. Build it in `app/robot_builder.py`. That module builds `IRSimEngine` now.
