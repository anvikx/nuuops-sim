# ArNetworking scan server

With `--arnet-port`, the sim serves the laser scans on the binary ArNetworking protocol, as the robot does on TCP 7272. A scan client that reads `Laser_1Current` from the robot can read it from the sim with no code change. The server is off by default, and the sim never opens port 7272 by itself.

```sh
NUUOPS_SIM_ARNET_USERNAME=sim NUUOPS_SIM_ARNET_PASSWORD='<password>' \
  uv run nuuops-sim --arnet-port 7272
```

The login comes from the two environment variables only. It is never a command-line argument, and the sim does not log it. Use a login that is made for the sim. Do not use the login of the robot.

## Requests

After the login, the server sends its request catalog. It has these entries, with the numbers of the robot:

| Number | Name             | Reply payload (little endian)                                                                                                                                                           |
| ------ | ---------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 433    | `getLocState`    | `u8` state, `u16` localization score (0 to 1000). State 0 when the score is at or above `localization_pass_score` of the profile, 2 below it.                                           |
| 457    | `updateNumbers`  | `i16` battery (0.1 %), `i32` x mm, `i32` y mm, `i16` heading deg, `i16` speed mm/s, `i16` turn rate deg/s, `i16` sideways speed (always 0), `i8` temperature deg C (-128 when unknown). |
| 1253   | `Laser_2Current` | `u32` point count, then `i32` x mm and `i32` y mm for each point, in map coordinates.                                                                                                   |
| 1255   | `Laser_1Current` | The same layout as `Laser_2Current`.                                                                                                                                                    |

The scan points are the same points that the ARCL command `rangeDeviceGetCurrent` gives. A beam with no hit in range gives no point.

A client can ask in two ways:

* **Once.** It sends a packet with the request number and no payload. The reply has the same number.
* **Periodic.** It sends `REQUEST` (129) with the request number (`u16`) and an interval in ms (`i32`). `REQUEST_STOP` (130) with the request number ends it.

| Interval | Replies                                                       |
| -------- | ------------------------------------------------------------- |
| Above 0  | One each time that much virtual time passed.                  |
| 0        | One for each tick.                                            |
| -1       | One each time the payload is different from the last one sent. |
| Below -1 | None. The sim ignores the request.                            |

The sim sends periodic replies at the end of a tick, after the sensors read the world. Thus the fastest rate is one reply for each tick (10 Hz), and a paused run sends none. The first reply of a new periodic request comes with the next tick.

The points of a scan go from the left side of the robot to the right, as on the LD-90 (measured for `Laser_1`, assumed for `Laser_2`). Laser noise is always on, so each scan is different from the one before. A client that passes a scan on only when it changed gets one scan for each tick.

Three [scan faults](faults.md#scan-faults) change this: a frozen laser, a repeated scan reply and late packets.

## Limits

| Limit                                | Value                                                        |
| ------------------------------------ | ------------------------------------------------------------ |
| Sessions at the same time            | 8. The sim closes the 9th.                                   |
| Time to complete the login           | 5 s of wall time                                             |
| Packet length                        | 8 to 65535 bytes                                             |
| Unsent data for one session          | 1 MiB. Above it, the sim closes that session.                |
| Packets held by `delay_arnet_output` | 1024 for one session. Above it, the sim closes that session. |

A packet with a bad sync, length or checksum ends the session. The other sessions continue.

## Wire format

Each packet is `0f 0c`, the length (`u16`, little endian, counts the full packet), the command (`u16`, little endian), the payload, and a checksum (`u16`, big endian). Text is a byte string with a NUL at its end.

The login:

1. The server sends `INTRODUCTION` (2): a version text, the port, two key numbers, a salt of 13 characters and the protocol version `6MTX`.
2. The client sends `INTRODUCTION` (2): its UDP port, the username, the 16 byte MD5 of the server key, the salt and the password, the protocol version and one byte. Then it sends `TCP_ONLY` (5). The server key of the sim is empty.
3. The server sends `CONNECTED` (5), or `REJECTED` (6) with reason 1 (bad login) or 4 (wrong protocol version) and closes the connection.
4. The server sends the catalog: `LIST` (129), the argument and return texts (131), the groups and flags (133) and an empty packet 7.

## Known limits of this server

[Known limitations](known-limitations.md#arnetworking) lists what is assumed and what the server does not do.
