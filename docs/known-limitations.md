# Known limitations

* Only the commands in [ARCL interface](arcl.md) exist.
* `mapObjectInfo` with an unknown name sends no end line.
* `rangeDeviceGetCurrent` with an unknown device name gives a `CommandErrorDescription:` line. This reply is assumed, as is the reply for a scan with no points (the prefix and the device name only).
* A scan read before the first tick has no points, on ARCL and on ArNetworking. The engine measures the first ranges in its first step.
* The goal occupied rule sees only laser hits within half the robot width (250 mm) of the target. With a 600 mm box centred on the target, a 40 s run gave no failure line: the robot stopped in front of the box.
* `doTask` has only `move`, `setHeading` and `deltaHeading`. `move` does not check forbidden areas.
* A reverse `move` is assumed: speed, clearance behind and the map stop. It does not see boxes, carts or people behind the robot.
* The `Failed doing task` line is assumed. No failed task was read on the robot.
* `Will do task` comes as an event after the `Interrupted:` line of the task it replaces. On the robot it is a direct reply to the command.
* There is one check type, `arcl_lines_in_order`.
* No endpoint lists the obstacles, and the run log does not record them.
* Carts do not avoid anything. A cart can drive through the robot.
* The robot plans around an obstacle only after it stops in front of it, not when it first sees it. The 1 s delay is assumed, not measured on the robot.
* The battery fills to 100% at once when it drains to `battery_refill_percent` (30% in `ld90-nuusku.yaml`). The robot docks itself at 25% instead. Remove the field for a drain to empty.
* Some profile values are `assumed`, for example the laser scan rate and the maximum range. They are not measured on the robot.
* In the window, a key held while the window loses focus keeps driving the robot for up to 0.6 s of sim time. Matplotlib has no focus lost event.
* The wandering people and the carts do not avoid the key-walked person. When one moves onto the person, the person can only step away from it.
* A held key needs the key repeat of the operating system to act longer than 0.6 s. With a repeat delay above 0.6 s, or in `free_run` mode, a held key can walk the person or drive the robot in bursts.
* The key-walked person keeps up to one grid cell (100 mm) more distance from walls than its radius needs. The radius (355 mm) holds the longest step, so the person needs a gap of about 910 mm to pass.
* The legs of the key-walked person were compared with one lab recording: 9 walks, 1158 scans, 2026-12-29. The width, the distance between the legs and the roundness are within 15% of it (medians). The visible depth of a leg is 32% lower (40 mm, not 59 mm), and two legs that join into one wide shape are rarer. Other clothes, shoes and distances are not checked. A person from **Add person** or a scenario is still one circle.
* No simulator reset exists, so the key-walked person has no reset behavior. Restart the sim for a new rehearsal.

## ArNetworking

The [ArNetworking scan server](arnetworking.md) follows one traffic capture from the robot. These points are assumed, because the capture does not show them:

* The catalog has only `getLocState`, `updateNumbers` and one `<laser>Current` entry for each laser of the profile. The robot has about 1000 entries. A client that needs another entry (for example `Laser_1Cumulative` or the DataStore) does not get it.
* The sim sends no reply to an unknown request number or to a served request that has a payload. The reply of the robot is not known.
* The layouts of `REQUEST` and `REQUEST_STOP` are not in the capture as bytes. They are the layouts that the NuuOps scan client sends. A 200 ms `REQUEST` for `updateNumbers` gave 10 replies in 2 s on the robot. Periodic laser requests were not recorded. The intervals 0 and -1 are assumed.
* The reply for a scan with no points is the count 0 only (`00 00 00 00`).
* `getLocState` has state 0 (initialized) at or above the pass score and state 2 (lost) below it. The state values and the score scale are from the catalog text of the robot. The pass score rule is assumed, and the sim never sends state 1 or 3.
* `updateNumbers` has the sideways speed at 0, and temperature -128 when the profile has no temperature.
* The meaning of packet 7 at the end of the catalog is not known. The sim sends it empty, as in the capture.
* The salt has 13 letters and digits. The two key numbers in `INTRODUCTION` are random and the sim does not use them. The port in `INTRODUCTION` is the listen port.
* The sim checks the checksum of each client packet. It is not known if the robot does.
* There is no UDP. A client must send `TCP_ONLY`.
* The scan and the pose in `updateNumbers` are from the same tick. On the robot they can be from different times.
* Replies come at the end of a tick, so the timing has a grain of 100 ms. The robot sent late bursts and duplicate scans. The sim sends them only when a [scan fault](faults.md#scan-faults) asks for them, at the time the fault gives, not at random.
* The cause of the duplicate scans and the late bursts on the robot is not known. The faults copy what the capture shows on the wire. It is assumed that a late burst keeps the packet order, and that a frozen laser keeps its points at the same map coordinates.
* `delay_arnet_output` holds packets for whole ticks. A delay of 967 ms becomes 1000 ms.
* A laser inside a map wall reads 0 on every beam. This occurs only when the robot is driven through a wall. What the robot reports there is not known.
* Laser range noise comes from one capture of `Laser_1` on a parked LD-90 (896 s, 427 beams): each beam reports in 10 mm steps with a spread of 6.3 mm. The sim uses Gaussian noise of 5.5 mm and then the 10 mm step. On the robot a beam changes its value in 50% of the scans, in the sim in about 55%. `Laser_2` was not measured and uses the same values.
* The robot leaves out about 45 of the 475 beams of a `Laser_1` scan, in about 13 places, and the set changes from scan to scan. The cause is not known. The sim sends each beam that has a hit.
* `robomo.map` does not have the furniture that a capture of the empty lab shows (2026-12-24, robot at the same place). A DR-SPAAM person detector with a static map filter found about 4 false persons in each captured scan, and about 0.05 in each sim scan on this map. With the captured objects added to a copy of the map, the sim also gave about 4, most of them at the same places. So a sim run on `robomo.map` shows far fewer false persons than the real lab. Add obstacles to the scenario before you trust a detector result from the sim.
