# Control API

Start it with `--control-port`. It has no authentication, so keep it on loopback (the default host).

| Method and path           | Description                                                                                      | Returns                                                                             |
| ------------------------- | ------------------------------------------------------------------------------------------------ | ----------------------------------------------------------------------------------- |
| `GET /status`             | Scenario, mode, `running` or `paused`, tick count, virtual time, check results.                  |                                                                                     |
| `POST /pause`             | Pause the tick loop.                                                                             |                                                                                     |
| `POST /resume`            | Resume the tick loop.                                                                            |                                                                                     |
| `POST /step`              | Run one tick. Needs a paused run.                                                                | `409` when the run is not paused                                                    |
| `POST /stop`              | End the run.                                                                                     |                                                                                     |
| `POST /faults`            | Queue a fault (JSON body). See [Faults](faults.md).                                              | `202`, `400` for bad JSON, `422` for an invalid fault                               |
| `POST /obstacles`         | Add an obstacle now. The body is an obstacle `body` from the [scenario](scenarios.md#obstacles). | `201`, `400` for bad JSON, `409` if the id is in use, `422` for an invalid obstacle |
| `DELETE /obstacles?id=ID` | Remove an obstacle or a person.                                                                  | `200`, `400` without exactly one `id`, `404` for an unknown id                      |
| `GET /log?after_line=N`   | Up to 200 run log records after line `N`, and `next_after_line` for the next page.               |                                                                                     |

A `POST /obstacles` body for a 1200 x 800 mm box:

```json
{
  "type": "box",
  "id": "box-1",
  "pose": {"x_mm": 1000, "y_mm": 2000, "heading_deg": 90},
  "length_mm": 1200,
  "width_mm": 800
}
```
