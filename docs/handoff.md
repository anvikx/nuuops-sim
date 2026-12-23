# Project status and handoff

State on 2026-12-17, at commit `5fba5ee` on `main`. Update this page when a phase ends or a decision changes.

## Objective

The sim lets NuuOps run against a simulated Omron LD-90 ("Nuusku") without the real robot. NuuOps must see the same ARCL lines, MQTT telemetry and FIWARE entities as from the robot. The end goal is an acceptance test. The same script runs on the sim and on Nuusku. The two runs must give the same line order, arrival times within 15%, and similar laser and localization data.

## What works

* Phases 0 to 5 are done, except the items in [Open work](#open-work-in-order) and [Blocked](#blocked).
* These parts work: tick loop and virtual clock, IR-SIM engine, people, ARCL server and commands, navigation with replanning, docking and battery.
* These parts also work: localization score, FIWARE writer, MQTT telemetry, laser scans on ARCL and ArNetworking, faults, control API, scenarios, Docker image and CI.
* The sim window (`--view`) with keyboard driving and mouse placement of obstacles. PR #1 cut the redraw to 5 times a second.
* The 7 shipped scenarios with checks pass in free run (checked on 2026-12-17). `idle.yaml` has no checks and waits for a client. CI runs `goto-arrive` in the container.
* A stand-in client tested the sim side of the NuuOps connection. NuuOps itself did not connect to the sim yet (see [Blocked](#blocked)).

## Open work, in order

1. **Sim window in a separate viewer process (planned, phase 7).** In a visible window one redraw took 3.1 s, and ARCL replies waited up to 3.85 s (probe of 2026-12-02). The plan moves drawing into a child process. Then the tick loop never waits on matplotlib, and IR-SIM always runs headless. This needs an end to end test that proves ARCL `status` replies stay fast while the viewer is slow. The design has open questions. Ask the maintainer for it before you start.
2. **Laser data over ARCL and ArNetworking (planned, phase 6).** Add the ARCL command `rangeDeviceGetCurrent`, and an ArNetworking server (port 7272 on the robot) with login, `getLocState`, `updateNumbers` and the current laser readings. Take the packet formats only from captured robot traffic. Fixtures must not hold credentials.
3. **Scenarios that are not written yet.** In the first, localization drops during a goto, and the robot must stop in under 2 s. This one needs NuuOps. In the second, the ARCL socket drops, and the client connects again and asks for status.
4. **NuuOps sensing against the compose stack.** The NuuOps sensing step was not run against the local FIWARE stack in `docker/compose.yaml`.
5. **A telemetry check type.** `people-cross-path` checks only "Going to" and "Arrived at". The slowdown, the stop and the score drop are not checked. A check type that compares a telemetry signal with a threshold within a time would close this. See [Extending the sim](extending.md#check-type).

## Blocked

| Item                                          | Blocked on                                                                                     |
| --------------------------------------------- | ---------------------------------------------------------------------------------------------- |
| One goto from NuuOps against the sim          | NuuOps could not be started locally.                                                           |
| Golden ARCL logs in `tests/golden/`           | Recorded ARCL traffic from Nuusku.                                                             |
| Calibration of limits, noise, score, timing   | Recorded robot data.                                                                           |
| Acceptance: same script on sim and Nuusku     | Recorded robot data and a working NuuOps connection.                                           |

## Not planned until needed

Start these only when NuuOps needs them:

* a camera fake (RTSP, ONVIF)
* more ArNetworking entries than the scans, `updateNumbers` and `getLocState`
* an MQTT DataStore
* VDA 5050 or ROS 2 plugins
* a MuJoCo engine adapter, for a robot that needs physics

The sim does not implement the queue commands (`queueShow` and others), because NuuOps never sends them.

Some follow-up work is in the NuuOps repository:

* a tool that records robot traffic
* NuuOps integration tests against a pinned sim version
* removal of the simulated robot inside NuuOps, after acceptance

## Open questions and risks

* **Speed limits conflict.** The map "Robot config" has `TransVelMax` 500 and `RotVelMax` 140, which can cap the robot below the path planning `MaxSpeed` 1000 that the profile uses. This is not resolved. See the comment in `profiles/ld90-nuusku.yaml`.
* **The map copy can be old.** `maps/robomo.map` has 11 forbidden areas. The live map had 12 at the time of the copy. The map config was not compared with the live config in MobilePlanner.
* **Assumed values.** Some profile values and robot behaviours are assumed, not measured. [Known limitations](known-limitations.md) lists them, and the profile tags them `assumed`. Calibration replaces them.
* **Unknown values.** For example `wheel_base_mm` has no value and waits for the LD-90 manual.
* **IR-SIM upgrade.** The engine reads private IR-SIM fields. Keep the pin, and test the window after each upgrade. See [Development](development.md#code-facts-that-can-surprise-you).
* **MQTT formats are assumed.** Rates, status words and the score format wait for a recording from the robot broker.
* **ArNetworking is checked against one capture.** [Known limitations](known-limitations.md#arnetworking) lists the assumed points. Two Python client tools of NuuOps read the catalog and the scans from the sim. The Java scan client of NuuOps was not run against it.

## Where things are

* User docs: the table in the [README](../README.md#documentation).
* Code tour, rules and tests: [Architecture](architecture.md), [Development](development.md), [Extending the sim](extending.md).
* History: `git log`. Each commit message gives the reason for the change.
* The maintainer keeps the task ledger and the system and low level design documents outside this repository. Ask for them at handoff.
