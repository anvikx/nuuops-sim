# Faults

Faults come from a scenario (`faults`, with `at_s`) or from `POST /faults` on the [control API](control-api.md). Each fault body has a `type`.

| Type                       | Fields                                                             |
| -------------------------- | ------------------------------------------------------------------ |
| `raise_estop`              | `hold_s`                                                           |
| `block_goal`               | `goal_name`                                                        |
| `fail_next_drive`          | none                                                               |
| `blind_laser`              | `laser_name`, `hold_s`                                             |
| `force_localization_score` | `score` (0 to 1), `hold_s`                                         |
| `delay_output`             | `delay_ms`, `duration_s`                                           |
| `drop_next_lines`          | `count`                                                            |
| `reorder_next_lines`       | `count` (at least 2)                                               |
| `drop_connection`          | none                                                               |
| `stall_telemetry`          | `hold_s`. Sends no MQTT message for that time. Needs `--mqtt-url`. |
| `step_back_clock`          | `step_ms`. Moves the MQTT `upd` clock back. Needs `--mqtt-url`.    |

Without `--mqtt-url`, an MQTT fault is logged and ignored, so the rest of the scenario still runs.

`faultsGet` lists the active robot faults as `Kind:subject`, for example `LaserBlind:<laser name>`.
