# Scenarios

A scenario is a YAML file that sets up one run. The sim checks all fields when it loads the file, and an unknown field is an error. This is `scenarios/stop-interrupts-goto.yaml`:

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

| File                                      | Purpose                                                                                                                                     |
| ----------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| `scenarios/idle.yaml`                     | Default. The robot waits in front of the dock for ARCL commands.                                                                            |
| `scenarios/goto-arrive.yaml`              | Drives from "Infront Of Dock" to Stage and checks the arrival.                                                                              |
| `scenarios/goto-past-forbidden-area.yaml` | Drives from Stage to HallwayMid. The shortest path touches the corner of a forbidden area, so the robot must keep its body out of the area. |
| `scenarios/goto-tight-spot.yaml`          | A `gotoPoint` to a point 427 mm from a row of map points. The robot must plan there with the map plan radius.                               |
| `scenarios/obstacles-block-path.yaml`     | A box blocks the path until 8 s, then a cart crosses it.                                                                                    |
| `scenarios/people-cross-path.yaml`        | Five people walk across the robot's path.                                                                                                   |
| `scenarios/reroute-around-box.yaml`       | A box stands on the path to Stage. The robot plans around it and arrives.                                                                   |
| `scenarios/scan-goal-occupied.yaml`       | A box stands on a `gotoPoint` target. The goto fails with `Error: Cannot find path`.                                                        |
| `scenarios/stop-interrupts-goto.yaml`     | A stop cuts a goto while it drives.                                                                                                         |

## Obstacles

`obstacles` adds a box, a person or a cart at `at_s`, and removes it at `until_s` if you give it. Each `body` has a `type` and an `id`. Ids must be unique over `people` and `obstacles`.

| Type     | Fields                                                                                                           |
| -------- | ---------------------------------------------------------------------------------------------------------------- |
| `box`    | `pose` (centre and heading), `length_mm` (along the heading), `width_mm`. Does not move.                         |
| `person` | `start`, optional `goal`, optional `group`. The same fields as an item in `people`.                              |
| `cart`   | `path` (2 or more points), `speed_mm_s`, `length_mm`, `width_mm`, `path_end` (`stop` or `loop`, default `stop`). |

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

A person without `goal` wanders. It walks to a random point 1 m to 10 m away. The point is in a straight line of sight and has room to stand. It can be in a forbidden area, because those areas are a rule for the robot only. The person picks the next point when it arrives. It also picks a new point after 25 s on one point, for example when a box or a crowd stops it. A wanderer cannot have a `group`. The walking speed range (0.8 m/s to 1.4 m/s) is a placeholder until recorded data exists.

People avoid map walls, boxes and other people. They do not avoid the robot or carts.

The robot stops in front of an obstacle on its path. When the path stays blocked for 1 s, the robot plans a new path around the laser hits. It tries again each second while the path stays blocked. These plans do not reset the map failure rules: a robot that makes no progress for `SecsToFail` replans, and fails after `NumTimesToReplan` such replans.

A self test in free run mode exits with the check result:

```sh
uv run nuuops-sim --scenario scenarios/goto-arrive.yaml --mode free_run
```
