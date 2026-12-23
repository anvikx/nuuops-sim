from dataclasses import dataclass

from nuuops_sim.app.planned_path_view import PlannedPathView
from nuuops_sim.engine import IRSimEngine
from nuuops_sim.runtime import FrameDrawer
from nuuops_sim.service import (
    BatteryModel,
    DockingController,
    ManualDriver,
    NavigationController,
    RangeDeviceReader,
    RobotBody,
    RobotSensors,
    RobotTelemetrySource,
)


@dataclass(frozen=True, slots=True)
class RobotParts:
    """The robot side of the graph: body, sensing, navigation and the state derived from them."""

    engine: IRSimEngine
    body: RobotBody
    sensors: RobotSensors
    navigation: NavigationController
    battery: BatteryModel
    docking: DockingController
    telemetry_source: RobotTelemetrySource
    range_devices: RangeDeviceReader
    # Only with the sim window, where keys can be held and the path drawn.
    manual_driver: ManualDriver | None
    planned_path_view: PlannedPathView | None
    frame_drawer: FrameDrawer | None
