# Sim window and keyboard driving

`--view` opens the IR-SIM window and redraws it on every 2nd tick (5 times a second), after the ARCL replies of the tick go out. It shows:

* map walls (lines) and scan points (dots)
* forbidden areas (red)
* goals (blue stars) and docks (green squares), with their names
* the robot, its laser rays, the people, boxes and carts
* the robot trail (gray), the last 5 minutes of travel (set with `--trail-minutes`)
* the planned path of the running goto, point goto or patrol leg (orange dashes)

Closing the window ends the run, the same as `SIGTERM`: the servers stop, the run log closes, and the sim prints the check summary.

The window needs a display, so it does not work in Docker. On the robomo map a redraw adds about 45 ms to a tick with the Agg renderer. A redraw on every tick made the tick longer than 100 ms, so the sim fell behind real time. The trail length has no measurable effect on this time.

When no goto, point goto or patrol runs, you can drive the robot from the keyboard. Click the window first so it gets the key presses.

| Key        | Action     |
| ---------- | ---------- |
| W or Up    | Forward    |
| S or Down  | Reverse    |
| A or Left  | Turn left  |
| D or Right | Turn right |

* Hold a key to drive. Release it and the robot stops.
* The speed is half the profile maximum. Opposite keys cancel out.
* Forward driving stops short of anything the lasers see, with the same stopping distance as route driving. Reverse has no such stop, because the lasers face forward.
* Driving away from the dock ends docking: the robot reports Undocked and stops charging.
* While a goto, point goto or patrol runs, the keys do nothing, so a NuuOps command takes control. Send `stop` to get control back early.
* Keyboard driving sends no ARCL event. NuuOps sees the new pose in `status`.

## Placing obstacles with the mouse

The buttons under the map put obstacles into the running world. Click a button (it turns gold), then click the map.

| Button     | Map clicks       | Obstacle                                                                |
| ---------- | ---------------- | ----------------------------------------------------------------------- |
| Add box    | 1                | A 600 x 600 mm box that stays there.                                    |
| Add person | 1                | A person without a goal, who wanders.                                   |
| Add cart   | 2: start and end | A 600 x 400 mm cart that drives from start to end and back at 300 mm/s. |

* Each button places one obstacle. Click it again for the next one.
* Click a gold button again to cancel.
* Clicks while the toolbar pans or zooms place nothing.
* The ids are `box-clicked-1`, `person-clicked-2` and so on. Remove an obstacle with `DELETE /obstacles?id=<id>` on the [control API](control-api.md).
* The sim does not check the place: a box on a wall or on the robot is accepted.
* The other window keys (save, quit, zoom, and IR-SIM pause and reset) are off, so they cannot change the world behind the sim clock.
