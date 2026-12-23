# ARCL interface

Each client must send the password first. Command words are case insensitive.

| Command                                 | Description                                                                                      |
| --------------------------------------- | ------------------------------------------------------------------------------------------------ |
| `goto <goal name>`                      | Drive to a map goal. The rest of the line is the goal name, for example `goto Lab Entrance`.     |
| `gotoPoint <x_mm> <y_mm> <heading_deg>` | Drive to a map point.                                                                            |
| `patrol <route>`                        | Drive a map route and repeat it. A name with spaces may be in double quotes.                     |
| `patrolOnce <route>`                    | Drive a map route once.                                                                          |
| `doTask <task> <value>`                 | Run one task. See [doTask](#dotask).                                                             |
| `stop`                                  | Stop the robot.                                                                                  |
| `dock`                                  | Drive to the dock and charge.                                                                    |
| `undock`                                | Drive straight forward off the dock for 3 s, on the docked heading. Only a docked robot undocks. |
| `queryDockStatus`                       | One `DockingState:` line: docking, forced and charge state.                                      |
| `status`                                | Status, battery, localization score, pose and temperature.                                       |
| `oneLineStatus`                         | The status on one line.                                                                          |
| `getGoals`                              | List the map goals.                                                                              |
| `getRoutes`                             | List the map routes.                                                                             |
| `queryMotors`                           | Motor state.                                                                                     |
| `faultsGet`                             | Active faults.                                                                                   |
| `mapObjectInfo <name>`                  | Details of one map object. A name with spaces may be in double quotes.                           |
| `rangeDeviceGetCurrent <device>`        | The current scan of `Laser_1` or `Laser_2` on one line, as `x y` pairs in map mm.                |

Navigation events (for example "Going to Stage", "Arrived at Stage", "Interrupted: Going to Stage") go to the connected clients.

## doTask

| Task           | Value                                                                              | Example                                |
| -------------- | ---------------------------------------------------------------------------------- | -------------------------------------- |
| `move`         | Distance in mm, straight. A whole number, not 0. A negative distance backs up.     | `doTask move 1000`, `doTask move -500` |
| `setHeading`   | Map heading in degrees, -180 to 180.                                               | `doTask setHeading 90`                 |
| `deltaHeading` | Turn in degrees, positive is counterclockwise. No limit, so 450 turns 450 degrees. | `doTask deltaHeading -30`              |

The robot sends `Will do task move 1000`, then `Doing task move 1000`, and at the end `Completed doing task move 1000`. A new task, `stop`, `goto` or the E-stop interrupts the task with `Interrupted: Doing task move 1000`.

`move` ahead uses the values of the robot task list from the profile: 400 mm/s, 200 mm front clearance and 50 mm side clearance. It does not drive around an obstacle. It stops at the front clearance, waits 2 s (`task_blocked_fail_s`) and fails with `Failed doing task move 1000`.

`move` back (a negative distance) works differently, because the lasers face forward:

* It backs up at `task_reverse_speed_mm_s`, 210 mm/s (TransNegVelMax).
* Only the static map stops it. It stops 200 mm before a map wall or point behind it, inside the footprint width plus the side clearance. Then it waits 2 s and fails.
* A box, cart or person behind the robot is not seen. The robot backs into it.
* The speed, the 200 mm behind and the stop at the map are assumed. No reverse task was read on the robot.

To turn around in place, use `doTask deltaHeading 180`. To face a map direction, use `setHeading`.

A turn does not stop on the exact heading, as a real robot does not. It ends at a random error inside the map `GoalAngleTol`, on either side of the target. The run seed sets the draws, so a run with the same seed ends on the same headings. The uniform spread is assumed, no robot reading gives it.

An unknown task or a bad value gives two lines, for example `CommandError: doTask zz` and `CommandErrorDescription: There was no task with name zz`.
