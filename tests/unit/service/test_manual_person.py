import math
from unittest.mock import MagicMock

import numpy as np
import pytest

from nuuops_sim.model import (
    CircleShape,
    ManualPersonSpec,
    ManualPlacementOutcome,
    ObstaclePose,
    PersonMoveRequest,
    PersonPlan,
    Pose,
    RobotBodySpec,
    WalkingSpeedChange,
    WorldModel,
)
from nuuops_sim.port import PersonMoveInput, SimEnginePort
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import BodyClearance, ManualPerson
from nuuops_sim.service.leg_outlines import OUTLINES_PER_LEG

DT_S = 0.1
TICK_TRAVEL_MM = 40.0
OPEN_WORLD = WorldModel(
    line_segments_mm=np.empty((0, 4), dtype=np.float64),
    points_mm=np.empty((0, 2), dtype=np.float64),
    goals=(),
    docks=(),
    forbidden_areas=(),
    routes=(),
    min_corner_mm=(0.0, 0.0),
    max_corner_mm=(10000.0, 10000.0),
)
SPEC = ManualPersonSpec(body_radius_mm=355.0)
ROBOT_BODY = RobotBodySpec(
    footprint_length_mm=696.0,
    footprint_width_mm=500.0,
    max_linear_velocity_mm_s=500.0,
    max_reverse_velocity_mm_s=210.0,
    max_angular_velocity_deg_s=140.0,
    linear_acceleration_mm_s2=250.0,
    angular_acceleration_deg_s2=270.0,
    linear_deceleration_mm_s2=300.0,
    angular_deceleration_deg_s2=150.0,
    emergency_deceleration_mm_s2=1300.0,
    lasers=(),
)
# The robot looks along map Y, with the person 1.5 m ahead of it.
ROBOT_POSE = Pose(5000.0, 3000.0, 90.0)
PLAN = PersonPlan("person-clicked-1", 5000.0, 4500.0)
RELEASED = PersonMoveRequest(0, 0)
RIGHT = PersonMoveRequest(1, 0)
UP = PersonMoveRequest(0, 1)
DOWN = PersonMoveRequest(0, -1)


class HeldKeys(PersonMoveInput):
    def __init__(self) -> None:
        self.request = RELEASED
        self.claim_count = 0
        self.free_count = 0

    def sample(self) -> PersonMoveRequest:
        return self.request

    def release(self) -> None:
        self.request = RELEASED

    def claim_keys(self) -> None:
        self.claim_count += 1

    def free_keys(self) -> None:
        self.free_count += 1
        self.request = RELEASED


class Rig:
    def __init__(self) -> None:
        self.keys = HeldKeys()
        self.engine = MagicMock(spec=SimEnginePort)
        self.engine.true_pose.return_value = ROBOT_POSE
        self.person = ManualPerson(
            self.keys,
            BodyClearance(OPEN_WORLD, SPEC.body_radius_mm),
            self.engine,
            ROBOT_BODY,
            SPEC,
            SeedSource(1).random_for("walked person"),
        )

    def walk(self, request, ticks=1, obstacles=()):
        self.keys.request = request
        for _ in range(ticks):
            self.person.step(DT_S, obstacles)

    def centre_mm(self):
        state = self.person.state()
        return state.x_mm, state.y_mm


@pytest.fixture
def rig():
    return Rig()


@pytest.fixture
def placed(rig):
    assert rig.person.place(PLAN, ()) is ManualPlacementOutcome.PLACED
    return rig


def test_nothing_is_there_before_a_placement(rig):
    assert rig.person.plan is None
    assert rig.person.leg_poses() == ()
    assert rig.person.state() is None
    assert not rig.person.is_touching_robot()


def test_placed_person_stands_on_two_legs_and_faces_the_way_the_robot_faces(placed):
    first_leg, second_leg = placed.person.leg_poses()

    assert placed.person.plan == PLAN
    assert (first_leg.obstacle_id, second_leg.obstacle_id) == ManualPerson.leg_ids_of(
        PLAN.person_id
    )
    assert first_leg.obstacle_id != second_leg.obstacle_id
    # No person has two equal legs.
    assert first_leg.shape != second_leg.shape
    # Heading 90 degrees: the feet are side by side along map X.
    assert (first_leg.x_mm, first_leg.y_mm) == pytest.approx((4895.0, 4500.0))
    assert (second_leg.x_mm, second_leg.y_mm) == pytest.approx((5105.0, 4500.0))
    assert placed.person.state().heading_deg == pytest.approx(90.0)


def test_the_keys_stay_with_the_robot_until_a_person_is_placed(rig):
    rig.walk(UP, ticks=3)
    assert rig.person.state() is None
    assert rig.keys.claim_count == 0

    rig.person.place(PLAN, ())

    # From here the arrows walk the person and no key may drive the robot.
    assert rig.keys.claim_count == 1
    assert rig.keys.free_count == 0


def test_a_refused_placement_leaves_the_keys_with_the_robot(rig):
    on_the_robot = PersonPlan(PLAN.person_id, ROBOT_POSE.x_mm, ROBOT_POSE.y_mm)

    assert rig.person.place(on_the_robot, ()) is ManualPlacementOutcome.BLOCKED

    assert rig.keys.claim_count == 0


def test_a_second_placement_is_refused_and_the_first_person_stays(placed):
    outcome = placed.person.place(PersonPlan("person-clicked-2", 8000.0, 8000.0), ())

    assert outcome is ManualPlacementOutcome.ALREADY_PLACED
    assert placed.person.plan == PLAN
    assert placed.centre_mm() == (5000.0, 4500.0)
    assert placed.keys.claim_count == 1


@pytest.mark.parametrize(
    ("x_mm", "y_mm", "obstacles"),
    [
        # 355 mm body next to the robot nose, which is 348 mm ahead of the robot centre.
        (5000.0, 3500.0, ()),
        (8000.0, 8000.0, (ObstaclePose("pillar", 8200.0, 8000.0, 0.0, CircleShape(100.0)),)),
        (-500.0, 5000.0, ()),
    ],
    ids=["on the robot", "on an obstacle", "off the map"],
)
def test_a_placement_without_room_for_the_body_is_refused(rig, x_mm, y_mm, obstacles):
    outcome = rig.person.place(PersonPlan("person-clicked-1", x_mm, y_mm), obstacles)

    assert outcome is ManualPlacementOutcome.BLOCKED
    assert rig.person.plan is None
    assert rig.person.leg_poses() == ()


@pytest.mark.parametrize(
    ("request_signs", "expected_step_mm"),
    [
        ((1, 0), (TICK_TRAVEL_MM, 0.0)),
        ((-1, 0), (-TICK_TRAVEL_MM, 0.0)),
        ((0, 1), (0.0, TICK_TRAVEL_MM)),
        ((0, -1), (0.0, -TICK_TRAVEL_MM)),
        ((1, 1), (TICK_TRAVEL_MM / math.sqrt(2.0), TICK_TRAVEL_MM / math.sqrt(2.0))),
        ((-1, 1), (-TICK_TRAVEL_MM / math.sqrt(2.0), TICK_TRAVEL_MM / math.sqrt(2.0))),
        ((0, 0), (0.0, 0.0)),
    ],
)
def test_one_tick_moves_the_body_40_mm_along_the_map_axes(placed, request_signs, expected_step_mm):
    placed.walk(PersonMoveRequest(*request_signs))

    x_mm, y_mm = placed.centre_mm()
    assert (x_mm - PLAN.start_x_mm, y_mm - PLAN.start_y_mm) == pytest.approx(expected_step_mm)


def test_distance_comes_from_sim_time_not_from_the_count_of_steps(placed):
    # Two half ticks must go as far as one tick. A fixed distance for each sample would
    # tie the speed to how often the keys are read.
    placed.keys.request = RIGHT
    placed.person.step(DT_S / 2.0, ())
    placed.person.step(DT_S / 2.0, ())

    assert placed.centre_mm() == pytest.approx((PLAN.start_x_mm + TICK_TRAVEL_MM, PLAN.start_y_mm))


def test_body_stands_on_the_tick_after_the_keys_are_released(placed):
    placed.walk(UP, ticks=5)
    centre_mm = placed.centre_mm()

    placed.walk(RELEASED, ticks=3)

    assert placed.centre_mm() == centre_mm
    assert placed.person.state().heading_deg == pytest.approx(90.0)


def test_heading_follows_the_walk_and_holds_at_rest(placed):
    placed.walk(RIGHT)
    assert placed.person.state().heading_deg == pytest.approx(0.0)

    placed.walk(RELEASED, ticks=2)

    assert placed.person.state().heading_deg == pytest.approx(0.0)


def test_a_step_into_an_obstacle_is_refused_and_the_gait_does_not_go_on(placed):
    pillar = ObstaclePose("pillar", 5000.0, 4965.0, 0.0, CircleShape(100.0))
    placed.walk(RIGHT)
    heading_deg = placed.person.state().heading_deg
    centre_mm = placed.centre_mm()

    placed.walk(UP, ticks=10, obstacles=(pillar,))

    assert placed.centre_mm() == centre_mm
    assert placed.person.state().heading_deg == heading_deg
    # The feet came to rest under the body. Feet that kept stepping would show a walking
    # person where nobody moves.
    for leg in placed.person.leg_poses():
        assert math.dist((leg.x_mm, leg.y_mm), centre_mm) == pytest.approx(
            SPEC.leg_spacing_mm / 2.0
        )


def test_a_step_into_the_robot_footprint_is_refused(placed):
    placed.walk(DOWN, ticks=40)

    # The robot nose is at y = 3348 mm. The body edge stops short of it.
    _, y_mm = placed.centre_mm()
    assert y_mm - SPEC.body_radius_mm >= 3348.0
    assert y_mm - SPEC.body_radius_mm < 3348.0 + TICK_TRAVEL_MM
    assert not placed.person.is_touching_robot()


def test_a_robot_that_drives_into_the_body_is_reported_as_touching(placed):
    placed.engine.true_pose.return_value = Pose(5000.0, 4000.0, 90.0)

    assert placed.person.is_touching_robot()


def test_a_robot_that_stops_in_front_of_the_legs_does_not_touch(placed):
    # The robot nose is 200 mm in front of the legs, where a Move stops for an obstacle. The
    # body circle reaches past the legs there, and a contact would fail the whole run.
    legs_front_y_mm = PLAN.start_y_mm - SPEC.leg_outer_radius_mm
    nose_y_mm = legs_front_y_mm - 200.0
    placed.engine.true_pose.return_value = Pose(5000.0, nose_y_mm - 348.0, 90.0)

    assert not placed.person.is_touching_robot()


def test_a_robot_that_drives_into_a_leg_behind_the_body_is_reported_as_touching(placed):
    # At a full step a leg reaches out of the contact circle about the body centre.
    placed.keys.request = UP
    for _ in range(40):
        placed.person.step(DT_S, ())
        _, centre_y_mm = placed.centre_mm()
        rear_leg = min(placed.person.leg_poses(), key=lambda leg: leg.y_mm)
        nose_y_mm = rear_leg.y_mm - rear_leg.shape.outer_radius_mm + 5.0
        if centre_y_mm - nose_y_mm > SPEC.contact_radius_mm:
            break
    else:
        pytest.fail("no step was long enough")

    placed.engine.true_pose.return_value = Pose(rear_leg.x_mm, nose_y_mm - 348.0, 90.0)
    assert placed.person.is_touching_robot()

    placed.engine.true_pose.return_value = Pose(rear_leg.x_mm, nose_y_mm - 358.0, 90.0)
    assert not placed.person.is_touching_robot()


def test_removal_takes_the_legs_away_and_frees_the_keys(placed):
    placed.keys.request = UP

    placed.person.remove()

    assert placed.person.plan is None
    assert placed.person.leg_poses() == ()
    assert placed.person.state() is None
    # With no person the keys drive the robot again.
    assert placed.keys.free_count == 1
    assert placed.person.place(PLAN, ()) is ManualPlacementOutcome.PLACED


def test_a_leg_changes_its_outline_when_it_steps_and_not_while_it_stands(placed):
    # The laser must not see the same edge for the whole walk. A standing leg that changed
    # would look like a moving one.
    versions_by_leg = [set(), set()]
    placed.keys.request = RIGHT
    for _ in range(100):
        before = placed.person.leg_poses()
        placed.person.step(DT_S, ())
        after = placed.person.leg_poses()
        for versions, old, new in zip(versions_by_leg, before, after, strict=True):
            versions.add(new.shape)
            if (old.x_mm, old.y_mm) == (new.x_mm, new.y_mm):
                assert new.shape is old.shape
                assert new.heading_deg == old.heading_deg

    assert [len(versions) for versions in versions_by_leg] == [OUTLINES_PER_LEG] * 2


def test_the_same_person_comes_back_after_a_removal(placed):
    shapes = [leg.shape for leg in placed.person.leg_poses()]

    placed.person.remove()
    placed.person.place(PLAN, ())

    assert [leg.shape for leg in placed.person.leg_poses()] == shapes


def test_state_carries_the_ground_truth_of_the_tick(placed):
    placed.walk(UP)

    state = placed.person.state()

    assert state.person_id == PLAN.person_id
    assert (state.x_mm, state.y_mm) == pytest.approx((5000.0, 4540.0))
    assert state.move_request == UP
    assert state.leg_centres_mm == tuple((leg.x_mm, leg.y_mm) for leg in placed.person.leg_poses())


@pytest.mark.parametrize(
    ("change", "tick_travel_mm"),
    [(WalkingSpeedChange.FASTER, 60.0), (WalkingSpeedChange.SLOWER, 20.0)],
)
def test_speed_change_applies_to_the_next_step(placed, change, tick_travel_mm):
    placed.walk(RIGHT)
    x_before_mm, _ = placed.centre_mm()

    placed.person.change_walking_speed(change)
    placed.walk(RIGHT)

    x_mm, _ = placed.centre_mm()
    assert x_mm - x_before_mm == pytest.approx(tick_travel_mm)


@pytest.mark.parametrize(
    ("change", "limit_mm_s"),
    [(WalkingSpeedChange.FASTER, 1400.0), (WalkingSpeedChange.SLOWER, 200.0)],
)
def test_speed_stops_at_its_limit(rig, change, limit_mm_s):
    # At 0 the keys would do nothing, and a negative speed would walk against the key.
    for _ in range(20):
        rig.person.change_walking_speed(change)

    assert rig.person.walking_speed_mm_s == limit_mm_s


def test_speed_stays_for_the_next_placement(placed):
    placed.person.change_walking_speed(WalkingSpeedChange.FASTER)
    placed.person.remove()
    placed.person.place(PLAN, ())

    assert placed.person.walking_speed_mm_s == 600.0


def test_legs_stay_inside_the_body_at_the_highest_speed(placed):
    # Only the body circle is checked against walls, so a leg outside it could be in a wall.
    for _ in range(5):
        placed.person.change_walking_speed(WalkingSpeedChange.FASTER)

    for request in (RIGHT, UP, RIGHT, DOWN, RELEASED, UP):
        for _ in range(7):
            placed.walk(request)
            centre_mm = placed.centre_mm()
            for leg in placed.person.leg_poses():
                foot_distance_mm = math.dist((leg.x_mm, leg.y_mm), centre_mm)
                assert foot_distance_mm + leg.shape.outer_radius_mm <= SPEC.body_radius_mm + 1e-6
