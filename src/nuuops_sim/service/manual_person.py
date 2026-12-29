import math
from collections.abc import Iterable
from typing import assert_never

from numpy.random import Generator  # noqa: TID251 (type only, the stream is injected)

from nuuops_sim.model import (
    ManualPersonSpec,
    ManualPersonState,
    ManualPlacementOutcome,
    ObstaclePose,
    PersonMoveRequest,
    PersonPlan,
    RectangleShape,
    RobotBodySpec,
    WalkingSpeedChange,
)
from nuuops_sim.port import PersonMoveInput, SimEnginePort
from nuuops_sim.service.body_clearance import BodyClearance, circle_overlaps
from nuuops_sim.service.leg_gait import LegGait
from nuuops_sim.service.leg_outlines import LegOutlines

ROBOT_OBSTACLE_ID = "robot"
LEG_ID_SUFFIXES = ("-leg-1", "-leg-2")
RELEASED = PersonMoveRequest(0, 0)
# The highest speed is normal human walking. The lowest one still moves the person.
MIN_WALKING_SPEED_MM_S = 200.0
MAX_WALKING_SPEED_MM_S = 1400.0
WALKING_SPEED_STEP_MM_S = 200.0


class ManualPerson:
    """One person who walks where the held keys point, on two legs that the laser sees.

    The body circle lives only here. It is checked against the walls, the obstacles and
    the robot footprint, and it never goes to the engine. The engine gets the two leg
    outlines, so a laser beam can pass between the legs.
    """

    def __init__(
        self,
        move_input: PersonMoveInput,
        clearance: BodyClearance,
        engine: SimEnginePort,
        robot_body: RobotBodySpec,
        spec: ManualPersonSpec,
        random_stream: Generator,
    ) -> None:
        self._move_input = move_input
        self._clearance = clearance
        self._engine = engine
        self._robot_shape = RectangleShape(
            robot_body.footprint_length_mm, robot_body.footprint_width_mm
        )
        self._spec = spec
        self._random_stream = random_stream
        self._walking_speed_mm_s = spec.walking_speed_mm_s
        # The same two legs for every placement of the run: it is the same person.
        self._leg_outlines = (LegOutlines(spec, random_stream), LegOutlines(spec, random_stream))
        # The plan and the gait are both set while the person is placed, and both None if not.
        self._plan: PersonPlan | None = None
        self._gait: LegGait | None = None
        self._last_request = RELEASED

    @staticmethod
    def leg_ids_of(person_id: str) -> tuple[str, str]:
        """Engine ids of the two legs. Neither leg is the left or the right one for good."""
        first_suffix, second_suffix = LEG_ID_SUFFIXES
        return f"{person_id}{first_suffix}", f"{person_id}{second_suffix}"

    @property
    def plan(self) -> PersonPlan | None:
        """The plan that placed the person, or None when no person is placed."""
        return self._plan

    @property
    def walking_speed_mm_s(self) -> float:
        return self._walking_speed_mm_s

    def change_walking_speed(self, change: WalkingSpeedChange) -> None:
        """Changes the speed by one step, within the limits. A removal keeps the speed."""
        match change:
            case WalkingSpeedChange.SLOWER:
                self._walking_speed_mm_s = max(
                    self._walking_speed_mm_s - WALKING_SPEED_STEP_MM_S, MIN_WALKING_SPEED_MM_S
                )
            case WalkingSpeedChange.FASTER:
                self._walking_speed_mm_s = min(
                    self._walking_speed_mm_s + WALKING_SPEED_STEP_MM_S, MAX_WALKING_SPEED_MM_S
                )
            case _:
                assert_never(change)

    def place(self, plan: PersonPlan, obstacles: Iterable[ObstaclePose]) -> ManualPlacementOutcome:
        """Stands the person at the plan start, facing the way the robot faces."""
        if self._plan is not None:
            return ManualPlacementOutcome.ALREADY_PLACED

        robot = self._robot_obstacle()
        if not self._clearance.has_room(plan.start_x_mm, plan.start_y_mm, (*obstacles, robot)):
            return ManualPlacementOutcome.BLOCKED

        self._plan = plan
        self._gait = LegGait(
            self._spec,
            plan.start_x_mm,
            plan.start_y_mm,
            robot.heading_deg,
            self._random_stream,
        )
        self._move_input.claim_keys()
        return ManualPlacementOutcome.PLACED

    def remove(self) -> None:
        self._plan = None
        self._gait = None
        self._last_request = RELEASED
        # With no person the keys drive the robot.
        self._move_input.free_keys()

    def step(self, dt_s: float, obstacles: Iterable[ObstaclePose]) -> None:
        """Walks one tick toward the held keys, or stands when the way is blocked."""
        if self._gait is None:
            return

        self._last_request = self._move_input.sample()
        if self._last_request.is_released:
            self._gait.settle(dt_s)
            return

        dx_mm, dy_mm = self._displacement_mm(self._last_request, dt_s)
        x_mm, y_mm = self._gait.centre_mm
        end_mm = (x_mm + dx_mm, y_mm + dy_mm)
        if not self._clearance.is_step_clear(
            (x_mm, y_mm), end_mm, (*obstacles, self._robot_obstacle())
        ):
            self._gait.settle(dt_s)
            return
        self._gait.walk(dx_mm, dy_mm)

    def leg_poses(self) -> tuple[ObstaclePose, ...]:
        if self._plan is None or self._gait is None:
            return ()
        return tuple(
            ObstaclePose(leg_id, x_mm, y_mm, heading_deg, outlines.for_step(step_count))
            for leg_id, (x_mm, y_mm), heading_deg, step_count, outlines in zip(
                self.leg_ids_of(self._plan.person_id),
                self._gait.feet_mm,
                self._gait.foot_headings_deg,
                self._gait.step_counts,
                self._leg_outlines,
                strict=True,
            )
        )

    def state(self) -> ManualPersonState | None:
        if self._plan is None or self._gait is None:
            return None
        x_mm, y_mm = self._gait.centre_mm
        return ManualPersonState(
            self._plan.person_id,
            x_mm,
            y_mm,
            self._gait.heading_deg,
            self._gait.feet_mm,
            self._last_request,
        )

    def is_touching_robot(self) -> bool:
        """True when the contact circle or a leg overlaps the robot footprint at this moment.

        The body circle does not count. It holds a full step, so it reaches past a person
        who stands, and a robot that stops in front of the legs can already be in it.
        """
        if self._gait is None:
            return False

        robot = self._robot_obstacle()
        if circle_overlaps(*self._gait.centre_mm, self._spec.contact_radius_mm, robot):
            return True
        return any(
            circle_overlaps(*foot_mm, outlines.for_step(step_count).outer_radius_mm, robot)
            for foot_mm, step_count, outlines in zip(
                self._gait.feet_mm, self._gait.step_counts, self._leg_outlines, strict=True
            )
        )

    def _robot_obstacle(self) -> ObstaclePose:
        pose = self._engine.true_pose()
        return ObstaclePose(
            ROBOT_OBSTACLE_ID, pose.x_mm, pose.y_mm, pose.heading_deg, self._robot_shape
        )

    def _displacement_mm(self, request: PersonMoveRequest, dt_s: float) -> tuple[float, float]:
        # A diagonal has two signs set. Dividing by the length keeps its speed the same.
        distance_mm = self._walking_speed_mm_s * dt_s
        sign_length = math.hypot(request.x_sign, request.y_sign)
        return (
            distance_mm * request.x_sign / sign_length,
            distance_mm * request.y_sign / sign_length,
        )
