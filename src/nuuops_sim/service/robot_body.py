import math

from nuuops_sim.model import Odometry, Pose, RobotBodySpec, Twist
from nuuops_sim.port import BodyPort, SimEnginePort

_ZERO_TWIST = Twist(linear_mm_s=0.0, angular_deg_s=0.0)
_ORIGIN = Pose(x_mm=0.0, y_mm=0.0, heading_deg=0.0)


def _move_toward(current: float, target: float, max_change: float) -> float:
    change = target - current
    if abs(change) <= max_change:
        return target
    return current + math.copysign(max_change, change)


def _is_slowing(current: float, target: float) -> bool:
    # Same sign and smaller magnitude, or to zero. A sign flip speeds up in the new direction.
    return abs(target) < abs(current) and current * target >= 0.0


def _ramped_axis(
    current: float,
    target: float,
    acceleration: float,
    deceleration: float,
    dt_s: float,
) -> float:
    rate = deceleration if _is_slowing(current, target) else acceleration
    return _move_toward(current, target, rate * dt_s)


class RobotBody(BodyPort):
    """Drive base: limits, own acceleration and deceleration ramp, watchdog, odometry.

    The body ramps itself so a stop takes the same time on any engine. The engine may
    ramp as well, which is harmless while its limits match the body spec.
    """

    def __init__(
        self,
        engine: SimEnginePort,
        body: RobotBodySpec,
        watchdog_timeout_s: float,
    ) -> None:
        if watchdog_timeout_s <= 0:
            msg = f"watchdog_timeout_s must be positive, got {watchdog_timeout_s}"
            raise ValueError(msg)
        self._engine = engine
        self._body = body
        self._watchdog_timeout_s = watchdog_timeout_s
        self._target_twist = _ZERO_TWIST
        self._sent_twist = _ZERO_TWIST
        self._is_emergency_stopping = False
        self._seconds_since_command_s = 0.0
        self._pose = _ORIGIN
        self._distance_mm = 0.0
        self._measured_twist = _ZERO_TWIST

    def command_velocity(self, twist: Twist) -> None:
        self._target_twist = self._clamped(twist)
        self._seconds_since_command_s = 0.0
        self._is_emergency_stopping = False

    def stop(self) -> None:
        self._target_twist = _ZERO_TWIST

    def emergency_stop(self) -> None:
        self._target_twist = _ZERO_TWIST
        self._is_emergency_stopping = True

    def odometry(self) -> Odometry:
        return Odometry(self._pose, self._measured_twist, self._distance_mm)

    def step(self, dt_s: float) -> None:
        """Run once per tick after navigation and before the engine step."""
        self._integrate_odometry(dt_s)
        self._seconds_since_command_s += dt_s
        if self._seconds_since_command_s > self._watchdog_timeout_s:
            self._target_twist = _ZERO_TWIST
        self._sent_twist = self._ramped(dt_s)
        self._engine.set_body_velocity(self._sent_twist)

    def _clamped(self, twist: Twist) -> Twist:
        linear_mm_s = min(
            max(twist.linear_mm_s, -self._body.max_reverse_velocity_mm_s),
            self._body.max_linear_velocity_mm_s,
        )
        limit_deg_s = self._body.max_angular_velocity_deg_s
        angular_deg_s = min(max(twist.angular_deg_s, -limit_deg_s), limit_deg_s)
        return Twist(linear_mm_s, angular_deg_s)

    def _ramped(self, dt_s: float) -> Twist:
        linear_deceleration_mm_s2 = (
            self._body.emergency_deceleration_mm_s2
            if self._is_emergency_stopping
            else self._body.linear_deceleration_mm_s2
        )
        return Twist(
            _ramped_axis(
                self._sent_twist.linear_mm_s,
                self._target_twist.linear_mm_s,
                self._body.linear_acceleration_mm_s2,
                linear_deceleration_mm_s2,
                dt_s,
            ),
            _ramped_axis(
                self._sent_twist.angular_deg_s,
                self._target_twist.angular_deg_s,
                self._body.angular_acceleration_deg_s2,
                self._body.angular_deceleration_deg_s2,
                dt_s,
            ),
        )

    def _integrate_odometry(self, dt_s: float) -> None:
        # Velocity is read before the engine step, so it is the one that held over
        # the previous tick. Midpoint heading keeps arcs accurate at 100 ms ticks.
        twist = self._engine.true_velocity()
        travel_mm = twist.linear_mm_s * dt_s
        turn_deg = twist.angular_deg_s * dt_s
        mid_heading_rad = math.radians(self._pose.heading_deg + turn_deg / 2)
        self._pose = Pose(
            self._pose.x_mm + travel_mm * math.cos(mid_heading_rad),
            self._pose.y_mm + travel_mm * math.sin(mid_heading_rad),
            self._pose.heading_deg + turn_deg,
        )
        self._distance_mm += abs(travel_mm)
        self._measured_twist = twist
