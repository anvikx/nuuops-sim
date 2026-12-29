"""The key-walked person as the laser sees it: two uneven legs, and no body circle."""

import pytest
from engine_helpers import CENTRE_BEAM_INDEX, CENTRE_LASER, WALL_X_MM, make_body, make_world

from nuuops_sim.engine import IRSimEngine
from nuuops_sim.engine.obstacle_teleporter import ObstacleTeleporter
from nuuops_sim.model import (
    ManualPersonSpec,
    ManualPlacementOutcome,
    ObstaclePose,
    OutlineShape,
    PersonMoveRequest,
    PersonPlan,
    Pose,
    Twist,
)
from nuuops_sim.port import PersonMoveInput
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import BodyClearance, ManualPerson

TICK_S = 0.1
RANGE_TOLERANCE_MM = 5.0
BODY_RADIUS_MM = 355.0
SPEC = ManualPersonSpec(BODY_RADIUS_MM)
PERSON_X_MM = 2000.0
WALL_RANGE_MM = WALL_X_MM - CENTRE_LASER.mount_x_mm
# The legs stand at y = +105 mm and y = -105 mm, 1733 mm ahead of the laser. That is 3.5
# degrees to each side, and the laser has one beam for each degree.
LEG_BEAM_OFFSET = 3
LEG_CENTRE_RANGE_MM = 1736.0
SETTLE_TICK_COUNT = 12


class HeldKeys(PersonMoveInput):
    def __init__(self) -> None:
        self.request = PersonMoveRequest(0, 0)

    def sample(self) -> PersonMoveRequest:
        return self.request

    def release(self) -> None:
        self.request = PersonMoveRequest(0, 0)

    def claim_keys(self) -> None:
        pass

    def free_keys(self) -> None:
        pass


def make_person(engine: IRSimEngine, keys: PersonMoveInput, x_mm: float, y_mm: float):
    person = ManualPerson(
        keys,
        BodyClearance(make_world(), BODY_RADIUS_MM),
        engine,
        make_body(CENTRE_LASER),
        SPEC,
        SeedSource(1).random_for("walked person"),
    )
    assert person.place(PersonPlan("person-clicked-1", x_mm, y_mm), ()) is (
        ManualPlacementOutcome.PLACED
    )
    return person


def scan(engine: IRSimEngine, person: ManualPerson):
    engine.set_obstacle_poses(person.leg_poses())
    engine.step(TICK_S)
    return engine.cast_rays(CENTRE_LASER)


def test_each_leg_gives_a_return_and_the_beam_between_them_reaches_the_wall(engine):
    person = make_person(engine, HeldKeys(), PERSON_X_MM, 0.0)

    ranges_mm = scan(engine, person)

    for leg_beam_index in (
        CENTRE_BEAM_INDEX - LEG_BEAM_OFFSET,
        CENTRE_BEAM_INDEX + LEG_BEAM_OFFSET,
    ):
        # The beam ends on the near side of the uneven leg, before the middle of it.
        assert LEG_CENTRE_RANGE_MM - SPEC.leg_outer_radius_mm <= ranges_mm[leg_beam_index]
        assert ranges_mm[leg_beam_index] < LEG_CENTRE_RANGE_MM
    # The centre beam goes through the middle of the 355 mm body circle. A body in the
    # engine would stop it there.
    assert ranges_mm[CENTRE_BEAM_INDEX] == pytest.approx(WALL_RANGE_MM, abs=RANGE_TOLERANCE_MM)


def test_a_wall_in_front_hides_both_legs(engine):
    person = make_person(engine, HeldKeys(), WALL_X_MM + 1000.0, 0.0)

    ranges_mm = scan(engine, person)

    near_centre_mm = ranges_mm[CENTRE_BEAM_INDEX - 10 : CENTRE_BEAM_INDEX + 11]
    assert near_centre_mm.max() <= WALL_RANGE_MM / 0.98
    assert near_centre_mm.min() == pytest.approx(WALL_RANGE_MM, abs=RANGE_TOLERANCE_MM)


def test_seen_from_the_side_the_near_leg_hides_the_far_leg(engine):
    # The detector gets one return there, not two. The fixture must keep this case and
    # must not move a leg to make the person easier to find.
    keys = HeldKeys()
    person = make_person(engine, keys, PERSON_X_MM, -400.0)
    keys.request = PersonMoveRequest(0, 1)
    for _ in range(10):
        person.step(TICK_S, ())
    keys.release()
    for _ in range(SETTLE_TICK_COUNT):
        person.step(TICK_S, ())
    near_leg_x_mm, far_leg_x_mm = sorted(pose.x_mm for pose in person.leg_poses())
    assert far_leg_x_mm - near_leg_x_mm == pytest.approx(SPEC.leg_spacing_mm)

    ranges_mm = scan(engine, person)

    near_leg_range_mm = near_leg_x_mm - CENTRE_LASER.mount_x_mm
    assert near_leg_range_mm - SPEC.leg_outer_radius_mm <= ranges_mm[CENTRE_BEAM_INDEX]
    assert ranges_mm[CENTRE_BEAM_INDEX] < near_leg_range_mm
    # Every beam ends on the near leg or on the wall. None ends on the far leg.
    far_leg_range_mm = far_leg_x_mm - CENTRE_LASER.mount_x_mm
    on_far_leg = abs(ranges_mm - far_leg_range_mm) < SPEC.leg_outer_radius_mm
    assert not on_far_leg.any()


@pytest.mark.parametrize(
    ("heading_deg", "near_side_mm"), [(180.0, 200.0), (90.0, 100.0), (0.0, 50.0), (-90.0, 100.0)]
)
def test_an_outline_turns_with_its_heading(engine, heading_deg, near_side_mm):
    # Ahead 200, left 100, behind 50 and right 100 mm.
    outline = OutlineShape((200.0, 100.0, 50.0, 100.0))
    engine.set_obstacle_poses([ObstaclePose("uneven", PERSON_X_MM, 0.0, heading_deg, outline)])
    engine.step(TICK_S)

    ranges_mm = engine.cast_rays(CENTRE_LASER)

    expected_mm = PERSON_X_MM - near_side_mm - CENTRE_LASER.mount_x_mm
    assert ranges_mm[CENTRE_BEAM_INDEX] == pytest.approx(expected_mm, abs=RANGE_TOLERANCE_MM)


def test_a_walk_makes_a_new_engine_object_only_when_a_leg_steps(engine, monkeypatch):
    # A new object costs much more than a move. One for each leg and tick would slow the sim.
    created_shapes = []
    create = ObstacleTeleporter._create

    def counted_create(teleporter, obstacle):
        created_shapes.append(obstacle.shape)
        create(teleporter, obstacle)

    monkeypatch.setattr(ObstacleTeleporter, "_create", counted_create)
    keys = HeldKeys()
    person = make_person(engine, keys, 1500.0, -2500.0)
    keys.request = PersonMoveRequest(0, 1)
    walk_tick_count = 100
    for _ in range(walk_tick_count):
        person.step(TICK_S, ())
        engine.set_obstacle_poses(person.leg_poses())
        engine.step(TICK_S)

    # 4000 mm at 290 mm or more for each step, and the first object of each leg.
    assert 2 + 7 <= len(created_shapes) <= 2 + 14


def test_legs_that_overlap_do_not_change_the_motion_of_the_robot():
    # IR-SIM marks two obstacles that overlap as in collision. Legs can overlap in a turn,
    # and that must not stop the robot.
    leg = OutlineShape((80.0,) * 12)
    overlapping_legs = [
        ObstaclePose("leg-1", PERSON_X_MM, 1000.0, 0.0, leg),
        ObstaclePose("leg-2", PERSON_X_MM, 1105.0, 0.0, leg),
    ]
    end_poses = []

    for obstacles in ([], overlapping_legs):
        engine = IRSimEngine()
        engine.reset(make_world(), make_body(CENTRE_LASER), Pose(0.0, 0.0, 0.0))
        engine.set_obstacle_poses(obstacles)
        for _ in range(20):
            engine.set_body_velocity(Twist(200.0, 0.0))
            engine.step(TICK_S)
        end_poses.append(engine.true_pose())

    assert end_poses[0].x_mm > 0.0
    assert end_poses[1] == end_poses[0]
