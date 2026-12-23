# Command line

```text
uv run nuuops-sim [options]
```

| Option                        | Default                             | Description                                                                           |
| ----------------------------- | ----------------------------------- | ------------------------------------------------------------------------------------- |
| `--scenario PATH`             | `<root>/scenarios/idle.yaml`        | Scenario YAML file.                                                                   |
| `--mode {real_time,free_run}` | `real_time`                         | `real_time` paces ticks to the wall clock. `free_run` runs ticks as fast as possible. |
| `--log-level LEVEL`           | `INFO`                              | Sim log lines on stderr. See [log levels](#log-levels).                               |
| `--arcl-host HOST`            | `127.0.0.1`                         | ARCL listen address.                                                                  |
| `--arcl-port PORT`            | `7171`                              | ARCL listen port.                                                                     |
| `--run-log PATH`              | `runs/<scenario>.jsonl`             | Run log file.                                                                         |
| `--orion-url URL`             | off                                 | Turns on the Orion-LD writer.                                                         |
| `--mqtt-url URL`              | off                                 | Turns on MQTT telemetry, `mqtts://host[:port]`. Port 8883 by default.                 |
| `--mqtt-ca-file PATH`         | `<root>/docker/mqtt/secrets/ca.crt` | CA that signed the broker certificate.                                                |
| `--arnet-port PORT`           | off                                 | Turns on the [ArNetworking scan server](arnetworking.md). The robot uses 7272.        |
| `--arnet-host HOST`           | `127.0.0.1`                         | ArNetworking listen address.                                                          |
| `--control-port PORT`         | off                                 | Turns on the HTTP control API.                                                        |
| `--control-host HOST`         | `127.0.0.1`                         | Control API listen address.                                                           |
| `--start-paused`              | off                                 | Starts with the tick loop paused.                                                     |
| `--view`                      | off                                 | Opens the IR-SIM window.                                                              |
| `--manual-person`             | off                                 | The arrow keys walk one clicked person. The keys drive the robot only while no person is placed. Needs `--view`. See [Sim window](sim-window.md). |
| `--trail-minutes MINUTES`     | `5`                                 | How much robot travel the window trail shows.                                         |
| `--root PATH`                 | current directory                   | Folder that holds `profiles/`, `maps/`, `scenarios/` and `runs/`.                     |

## Log levels

`INFO` shows ARCL connects, commands and robot events. `DEBUG` adds status polls and replies. Libraries stay at `WARNING`.

## Environment variables

| Environment variable        | Default  | Description                                                                                  |
| --------------------------- | -------- | -------------------------------------------------------------------------------------------- |
| `NUUOPS_SIM_ARCL_PASSWORD`  | `nuuops` | ARCL login password. Set it whenever the port is reachable from other machines.              |
| `NUUOPS_SIM_MQTT_USERNAME`  | none     | MQTT login. Needed with `--mqtt-url`.                                                        |
| `NUUOPS_SIM_MQTT_PASSWORD`  | none     | MQTT password. Needed with `--mqtt-url`. Never a CLI argument, because `ps` shows arguments. |
| `NUUOPS_SIM_ARNET_USERNAME` | none     | ArNetworking login. Needed with `--arnet-port`.                                              |
| `NUUOPS_SIM_ARNET_PASSWORD` | none     | ArNetworking password. Needed with `--arnet-port`. Never a CLI argument.                     |

To keep the passwords in a file, copy `.env.example` to `.env`, set the values and run `chmod 600 .env`. git and Docker ignore `.env`. uv loads it, and a variable set in the shell takes precedence:

```sh
uv run --env-file .env nuuops-sim --mqtt-url mqtts://127.0.0.1:8883
```

## Exit codes

| Code | Meaning                                                                                                                                           |
| ---- | ------------------------------------------------------------------------------------------------------------------------------------------------- |
| 0    | The run ended and every check passed.                                                                                                             |
| 1    | At least one check failed, or the robot touched the key-walked person (`--manual-person`).                                                        |
| 2    | The sim could not start: bad scenario, profile or map, a bad `--mqtt-url`, a missing MQTT or ArNetworking login, a missing CA file, a bad `--arnet-port`, or an OS error such as a port in use. |
| 130  | Stopped with Ctrl+C.                                                                                                                              |
