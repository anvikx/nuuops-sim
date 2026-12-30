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

| Button      | Map clicks       | Obstacle                                                                |
| ----------- | ---------------- | ----------------------------------------------------------------------- |
| Add box     | 1                | A 600 x 600 mm box that stays there.                                    |
| Add person  | 1                | A person without a goal, who wanders. Add as many as you need.          |
| Walk person | 1                | The one person that the arrow keys walk. See the next section.          |
| Add cart    | 2: start and end | A 600 x 400 mm cart that drives from start to end and back at 300 mm/s. |

* Each button places one obstacle. Click it again for the next one.
* Click a gold button again to cancel.
* **Remove all** removes every obstacle that you placed with the mouse, also the person that the arrow keys walk. It also cancels a gold button. Obstacles of the scenario and of the control API stay.
* Clicks while the toolbar pans or zooms place nothing.
* The ids are `box-clicked-1`, `person-clicked-2` and so on. To remove only one, use `DELETE /obstacles?id=<id>` on the [control API](control-api.md).
* The sim does not check the place: a box on a wall or on the robot is accepted.
* The other window keys (save, quit, zoom, and IR-SIM pause and reset) are off, so they cannot change the world behind the sim clock.

## Walking one person with the arrow keys

**Walk person** is for a Follow Me rehearsal. NuuOps drives the robot through ARCL, and you walk the person that the robot must follow.

* While no walked person is placed, W, S, A, D and the arrows drive the robot. People from **Add person** do not change this.
* While the walked person is placed, the arrows walk the person and no key drives the robot, also not W, S, A and D. A robot that drives by key stops when you place the walked person.
* A key that is down when you place or remove the walked person does nothing until you release it. Press it again to walk or to drive.
* The person stands where you click and does not wander. A second **Walk person** click places nothing while that person exists. To place a new one, click **Remove all**, or remove only the person with `DELETE /obstacles?id=<id>`.
* The click must leave room for the body (355 mm radius) from walls, the robot and the other obstacles. If not, the sim logs a warning and places nothing.
* The person can stand and walk in a forbidden area. Forbidden areas are a rule for the robot only.
* Up and Down move the person along map Y. Right and Left move it along map X. Opposite keys cancel out.
* The row under the map shows the walking speed: `Speed 400 mm/s [-] [+]`. A click on **-** or **+** changes it by 200 mm/s, from 200 to 1400 mm/s, also while the person walks. The speed is the same on a diagonal. **Remove all** keeps it, and each start of the sim begins at 400 mm/s. The step length does not change with the speed, so a fast person takes more steps, not longer ones.
* A step that would put the body into a wall, the robot or an obstacle does not happen. The person does not slide along the wall.
* The laser sees two legs, not the body. Each leg is an uneven oval of about 170 x 140 mm, and the two legs have different sizes. A leg changes its outline a little at each step. A person from **Add person** or a scenario is one circle of 250 mm radius for the laser. The legs step in turn, 290 to 450 mm for each step and 190 to 230 mm apart sideways. These sizes come from a comparison with one lab recording (9 walks), see [Known limitations](known-limitations.md). They are not measurements of one person.
* A key press walks the person for 0.6 s of sim time at most. The key repeat of the operating system renews it while you hold the key. Thus a key release that the window did not get (you clicked the chat window) stops the person after 0.6 s. The same limit applies to a key that drives the robot.
* A short tap moves the person one tick: at 400 mm/s this is 40 mm, or 28 mm on each axis with two arrows.
* Pause, the removal of the person and the close of the window release all keys.
* The run log gets one `manual_person` record for each tick, from the first tick in which the laser can see the legs (the tick after the click), see [Architecture](architecture.md#run-log). The sim sends none of these values to a client.
* If the robot touches the person (a circle of 250 mm radius about the body centre, or a leg), the run fails: the result gets the failed check `no_robot_contact_with_person` and the exit code is 1. The sim also logs an error and sets `is_touching_robot` in the record. The run goes on after the contact.
