# Known limitations

* Only the commands in [ARCL interface](arcl.md) exist.
* `mapObjectInfo` with an unknown name sends no end line.
* `doTask` has only `move`, `setHeading` and `deltaHeading`. `move` does not check forbidden areas.
* A reverse `move` is assumed: speed, clearance behind and the map stop. It does not see boxes, carts or people behind the robot.
* The `Failed doing task` line is assumed. No failed task was read on the robot.
* `Will do task` comes as an event after the `Interrupted:` line of the task it replaces. On the robot it is a direct reply to the command.
* There is one check type, `arcl_lines_in_order`.
* No endpoint lists the obstacles, and the run log does not record them.
* Carts do not avoid anything. A cart can drive through the robot.
* The robot plans around an obstacle only after it stops in front of it, not when it first sees it. The 1 s delay is assumed, not measured on the robot.
* The battery fills to 100% at once when it drains to `battery_refill_percent` (30% in `ld90-nuusku.yaml`). The robot docks itself at 25% instead. Remove the field for a drain to empty.
* Some profile values are `assumed`, for example laser range noise. They are not measured on the robot.
* In the window, a key held while the window loses focus keeps driving until you press and release it again. Matplotlib has no focus lost event.
