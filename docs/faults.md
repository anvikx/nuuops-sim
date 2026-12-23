# Faults

Faults come from a scenario (`faults`, with `at_s`) or from `POST /faults` on the [control API](control-api.md). Each fault body has a `type`.

| Type                       | Fields                                                                                           |
| -------------------------- | ------------------------------------------------------------------------------------------------ |
| `raise_estop`              | `hold_s`                                                                                         |
| `block_goal`               | `goal_name`                                                                                      |
| `fail_next_drive`          | none                                                                                             |
| `blind_laser`              | `laser_name`, `hold_s`                                                                           |
| `force_localization_score` | `score` (0 to 1), `hold_s`                                                                       |
| `delay_output`             | `delay_ms`, `duration_s`                                                                         |
| `drop_next_lines`          | `count`                                                                                          |
| `reorder_next_lines`       | `count` (at least 2)                                                                             |
| `drop_connection`          | none                                                                                             |
| `stall_telemetry`          | `hold_s`. Sends no MQTT message for that time. Needs `--mqtt-url`.                               |
| `step_back_clock`          | `step_ms`. Moves the MQTT `upd` clock back. Needs `--mqtt-url`.                                  |
| `freeze_laser`             | `laser_name`, `hold_s`. The laser keeps its last scan for that time.                             |
| `repeat_scan_reply`        | `laser_name`, `count`. Sends the last timed scan reply again. Needs `--arnet-port`.              |
| `delay_arnet_output`       | `delay_ms` (at most 10000), `duration_s`. Sends ArNetworking packets late. Needs `--arnet-port`. |

Without `--mqtt-url`, an MQTT fault is logged and ignored, so the rest of the scenario still runs. The same applies to an ArNetworking fault without `--arnet-port`.

`faultsGet` lists the active robot faults as `Kind:subject`, for example `LaserBlind:<laser name>`. A frozen laser is not in this list. The robot does not report a sensor that repeats its data, so a client must find it from the scans.

## Scan faults

These three faults make the scan defects of one LD-90 capture (8708 scan packets in 896 s): 805 packets were equal to the one before, never three in a row, and 11 gaps were longer than 500 ms (967 ms at most), each with a burst of 3 to 6 packets after it.

| Fault                | What a scan client sees                                                                                     |
| -------------------- | ----------------------------------------------------------------------------------------------------------- |
| `freeze_laser`       | Replies on time, on ARCL and ArNetworking. The scan points do not change. The pose in `updateNumbers` does. |
| `repeat_scan_reply`  | The next `count` timed replies of `<laser_name>Current` are equal to the reply before them.                 |
| `delay_arnet_output` | No packet for `delay_ms`, then the held packets in the order they were made, then the usual rate.           |

`freeze_laser`:

* A hold of N ticks gives N equal scans. A second fault starts the hold again.
* The points stay at the same map coordinates while the robot moves. It is assumed that the robot does the same.
* Each reader of the laser gets the kept scan: the localization score, the obstacle speed limit and the goal occupied rule too. Observed in `goto-arrive` with a hold of 5 s on `Laser_1` during the drive: the score fell from 0.86 to 0.05, `getLocState` went to state 2 (lost), and the score came back after the hold. The path had no obstacle, so the drive did not change.
* A laser frozen before its first scan takes that scan first.

`repeat_scan_reply`:

* It acts on each open session, and only on a request with an interval of 0 or above. On-change requests (-1) and single requests get new data.
* A session with no timed reply yet keeps the count for the replies after its first one.
* The fault has no random part. For the 9.2% of the capture, put faults with `count: 1` at the times you want.
* A laser name with no scan request is an error in the tick that applies the fault, as an unknown laser is for `blind_laser` and `freeze_laser`. `POST /faults` still answers `202`, because it only queues the fault. Observed for `freeze_laser` in a paused run: the `POST /step` of that tick answered `500`, and the next steps ran.

`delay_arnet_output`:

* Each packet made in the next `duration_s` waits `delay_ms` of virtual time. A packet made later waits behind the held ones, so the order in one session never changes.
* For one gap and then a burst, as in the capture, use `duration_s: 0.1`. With a longer `duration_s` the client first gets one late packet for each tick, and the burst comes `delay_ms` after the end of `duration_s`.
* A `duration_s` below 0.1 holds no periodic reply, because the first one is made a full tick after the fault.
* The sim holds each packet and sends them all. In the capture a burst had 1 to 7 packets, for example 3 after the 967 ms gap, so the robot sent fewer packets than the gap had ticks.
* A held packet keeps the payload of the tick that made it. The burst thus has different scans, as in the capture.
* Held packets leave at the end of a tick. A delay is therefore rounded up to whole ticks (100 ms), and the burst is one tick wide.
* The login reply is not held. The catalog and single replies are.
* One session holds at most 1024 packets. Above that, the sim closes the session.
