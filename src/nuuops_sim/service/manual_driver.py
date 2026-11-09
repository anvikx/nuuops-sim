from nuuops_sim.model import ManualDriveRequest, RobotActivity, RobotBodySpec, Twist
from nuuops_sim.port import ManualDriveInput
from nuuops_sim.service.navigation_controller import NavigationController
from nuuops_sim.service.obstacle_speed_limiter import ObstacleSpeedLimiter

# Assumed, not from the map or the profile: half speed stays easy to steer by key.
MANUAL_SPEED_RATIO = 0.5
_STILL = Twist(linear_mm_s=0.0, angular_deg_s=0.0)
_STRAIGHT_AHEAD_DEG = 0.0
_ROUTE_ACTIVITIES = frozenset(
    {
        RobotActivity.GOING_TO_GOAL,
        RobotActivity.GOING_TO_POINT,
        RobotActivity.PATROLLING,
    }
)


class ManualDriver:
    """Drives the robot from held keys while no goto or patrol runs.

    A goto or patrol from ARCL takes control: held keys are ignored until it ends. Run once
    per tick after the ARCL commands and before the navigation step.

    Forward speed is capped by the laser safety, as on the real robot. Reverse is not: the
    LD-90 lasers face forward and see nothing behind it.
    """

    def __init__(
        self,
        navigation: NavigationController,
        drive_input: ManualDriveInput,
        body: RobotBodySpec,
        limiter: ObstacleSpeedLimiter,
    ) -> None:
        self._navigation = navigation
        self._drive_input = drive_input
        self._body = body
        self._limiter = limiter
        self._is_driving = False

    def step(self) -> None:
        request = self._drive_input.request()
        if self._navigation.activity in _ROUTE_ACTIVITIES:
            # Forget the keys, so a later release sends no stop that would cut the route.
            self._is_driving = False
            return

        if not request.is_released:
            self._navigation.drive_velocity(self._twist_for(request))
            self._is_driving = True
            return

        if self._is_driving:
            # Stop at release, not when the drive command times out.
            self._navigation.drive_velocity(_STILL)
            self._is_driving = False

    def _twist_for(self, request: ManualDriveRequest) -> Twist:
        return Twist(
            linear_mm_s=self._linear_mm_s(request.linear_sign),
            angular_deg_s=(
                request.angular_sign * MANUAL_SPEED_RATIO * self._body.max_angular_velocity_deg_s
            ),
        )

    def _linear_mm_s(self, linear_sign: int) -> float:
        if linear_sign < 0:
            return -MANUAL_SPEED_RATIO * self._body.max_reverse_velocity_mm_s
        if linear_sign == 0:
            return 0.0
        return min(
            MANUAL_SPEED_RATIO * self._body.max_linear_velocity_mm_s,
            self._limiter.max_speed_mm_s(_STRAIGHT_AHEAD_DEG),
        )
