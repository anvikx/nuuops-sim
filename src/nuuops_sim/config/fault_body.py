from typing import Annotated

from pydantic import Field

from nuuops_sim.config.blind_laser_fault import BlindLaserFault
from nuuops_sim.config.block_goal_fault import BlockGoalFault
from nuuops_sim.config.delay_arnet_output_fault import DelayArnetOutputFault
from nuuops_sim.config.delay_output_fault import DelayOutputFault
from nuuops_sim.config.drop_connection_fault import DropConnectionFault
from nuuops_sim.config.drop_next_lines_fault import DropNextLinesFault
from nuuops_sim.config.fail_next_drive_fault import FailNextDriveFault
from nuuops_sim.config.force_localization_score_fault import ForceLocalizationScoreFault
from nuuops_sim.config.freeze_laser_fault import FreezeLaserFault
from nuuops_sim.config.raise_estop_fault import RaiseEstopFault
from nuuops_sim.config.reorder_next_lines_fault import ReorderNextLinesFault
from nuuops_sim.config.repeat_scan_reply_fault import RepeatScanReplyFault
from nuuops_sim.config.stall_telemetry_fault import StallTelemetryFault
from nuuops_sim.config.step_back_clock_fault import StepBackClockFault

FaultBody = Annotated[
    DropConnectionFault
    | DelayOutputFault
    | DropNextLinesFault
    | ReorderNextLinesFault
    | ForceLocalizationScoreFault
    | BlindLaserFault
    | FreezeLaserFault
    | BlockGoalFault
    | FailNextDriveFault
    | RaiseEstopFault
    | StallTelemetryFault
    | StepBackClockFault
    | RepeatScanReplyFault
    | DelayArnetOutputFault,
    Field(discriminator="type"),
]
