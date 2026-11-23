# Robot profile and maps

* `maps/robomo.map` is an ARIA map from MobilePlanner. The sim reads walls, scan points, goals, routes, docks and forbidden areas from it.
* `profiles/ld90-nuusku.yaml` holds the robot numbers. Each value has a source tag:
  * `map`: read from a `ConfigParam` line of the map.
  * `from_robot` or `from_record`: taken from the robot or from recorded data.
  * `assumed`: no robot source has it yet.
  * `unknown`: not known.

To add a map or a robot, put the files in `maps/` and `profiles/` and name them in a scenario.
