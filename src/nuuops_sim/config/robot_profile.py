from pydantic import BaseModel, Field

from nuuops_sim.config.laser_profile import LaserProfile
from nuuops_sim.config.non_negative_sourced_float import NonNegativeSourcedFloat
from nuuops_sim.config.positive_sourced_float import PositiveSourcedFloat
from nuuops_sim.config.positive_sourced_int import PositiveSourcedInt
from nuuops_sim.config.sourced_bool import SourcedBool
from nuuops_sim.config.sourced_float import SourcedFloat
from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG
from nuuops_sim.model.laser_spec import LaserSpec
from nuuops_sim.model.robot_body_spec import RobotBodySpec


class RobotProfile(BaseModel):
    """Every number carries a source, so a guess cannot pass as a measured value."""

    model_config = STRICT_MODEL_CONFIG

    name: str = Field(min_length=1)
    footprint_length_mm: PositiveSourcedFloat
    footprint_width_mm: PositiveSourcedFloat
    turn_radius_mm: PositiveSourcedFloat
    wheel_base_mm: PositiveSourcedFloat
    max_linear_velocity_mm_s: PositiveSourcedFloat
    max_reverse_velocity_mm_s: PositiveSourcedFloat
    max_angular_velocity_deg_s: PositiveSourcedFloat
    linear_acceleration_mm_s2: PositiveSourcedFloat
    linear_deceleration_mm_s2: PositiveSourcedFloat
    angular_acceleration_deg_s2: PositiveSourcedFloat
    angular_deceleration_deg_s2: PositiveSourcedFloat
    absolute_max_linear_velocity_mm_s: PositiveSourcedFloat
    absolute_max_angular_velocity_deg_s: PositiveSourcedFloat
    emergency_deceleration_mm_s2: PositiveSourcedFloat
    watchdog_timeout_s: PositiveSourcedFloat
    arrival_position_tolerance_mm: NonNegativeSourcedFloat
    arrival_heading_tolerance_deg: NonNegativeSourcedFloat
    seconds_to_fail_s: PositiveSourcedFloat
    replan_attempt_limit: PositiveSourcedInt
    goal_occupied_fail_distance_mm: NonNegativeSourcedFloat
    front_clearance_mm: NonNegativeSourcedFloat
    plan_free_space_mm: NonNegativeSourcedFloat
    plan_resolution_mm: PositiveSourcedFloat
    use_radius_for_plan: SourcedBool
    side_clearance_at_slow_speed_mm: NonNegativeSourcedFloat
    side_clearance_at_fast_speed_mm: NonNegativeSourcedFloat
    front_padding_at_slow_speed_mm: NonNegativeSourcedFloat
    front_padding_at_fast_speed_mm: NonNegativeSourcedFloat
    slow_speed_mm_s: PositiveSourcedFloat
    fast_speed_mm_s: PositiveSourcedFloat
    task_move_speed_mm_s: PositiveSourcedFloat
    task_reverse_speed_mm_s: PositiveSourcedFloat
    task_front_clearance_mm: NonNegativeSourcedFloat
    task_side_clearance_mm: NonNegativeSourcedFloat
    task_blocked_fail_s: PositiveSourcedFloat
    slow_down_localization_score_threshold: PositiveSourcedFloat
    slow_down_min_linear_velocity_mm_s: PositiveSourcedFloat
    localization_pass_score: PositiveSourcedFloat
    docking_linear_velocity_mm_s: PositiveSourcedFloat
    docking_angular_velocity_deg_s: PositiveSourcedFloat
    battery_capacity_wh: PositiveSourcedFloat
    low_charge_warning_percent: NonNegativeSourcedFloat
    # Sim only, not a robot setting. Absent keeps the drain to empty.
    battery_refill_percent: NonNegativeSourcedFloat | None = None
    # Not required: unknown gives no reading, as on a robot without the sensor.
    idle_temperature_deg_c: SourcedFloat
    drive_temperature_rise_deg_c: NonNegativeSourcedFloat
    temperature_time_constant_s: PositiveSourcedFloat
    lasers: tuple[LaserProfile, ...] = Field(min_length=1)

    def laser_specs(self) -> tuple[LaserSpec, ...]:
        return tuple(laser.to_laser_spec() for laser in self.lasers)

    def to_body_spec(self) -> RobotBodySpec:
        """Fails when a number the engine needs is unknown."""
        return RobotBodySpec(
            footprint_length_mm=self.footprint_length_mm.require("footprint_length_mm"),
            footprint_width_mm=self.footprint_width_mm.require("footprint_width_mm"),
            max_linear_velocity_mm_s=self.max_linear_velocity_mm_s.require(
                "max_linear_velocity_mm_s"
            ),
            max_reverse_velocity_mm_s=self.max_reverse_velocity_mm_s.require(
                "max_reverse_velocity_mm_s"
            ),
            max_angular_velocity_deg_s=self.max_angular_velocity_deg_s.require(
                "max_angular_velocity_deg_s"
            ),
            linear_acceleration_mm_s2=self.linear_acceleration_mm_s2.require(
                "linear_acceleration_mm_s2"
            ),
            angular_acceleration_deg_s2=self.angular_acceleration_deg_s2.require(
                "angular_acceleration_deg_s2"
            ),
            linear_deceleration_mm_s2=self.linear_deceleration_mm_s2.require(
                "linear_deceleration_mm_s2"
            ),
            angular_deceleration_deg_s2=self.angular_deceleration_deg_s2.require(
                "angular_deceleration_deg_s2"
            ),
            emergency_deceleration_mm_s2=self.emergency_deceleration_mm_s2.require(
                "emergency_deceleration_mm_s2"
            ),
            lasers=self.laser_specs(),
        )
