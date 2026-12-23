"""The key-walked person as the laser sees it: two leg circles, and no body circle."""

import pytest
from engine_helpers import CENTRE_BEAM_INDEX, CENTRE_LASER, WALL_X_MM, make_body, make_world

from nuuops_sim.engine import IRSimEngine
from nuuops_sim.model import (
    ManualPersonSpec,
    ManualPlacementOutcome,
    PersonMoveRequest,
    PersonPlan,
)
from nuuops_sim.port import PersonMoveInput
from nuuops_sim.service import BodyClearance, ManualPerson

TICK_S = 0.1
RANGE_TOLERANCE_MM = 5.0
BODY_RADIUS_MM = 250.0
SPEC = ManualPersonSpec(BODY_RADIUS_MM)
PERSON_X_MM = 2000.0
WALL_RANGE_MM = WALL_X_MM - CENTRE_LASER.mount_x_mm
# The legs stand at y = +120 mm and y = -120 mm, 1733 mm ahead of the laser. That is 4
# degrees to each side, and the laser has one beam for each degree.
LEG_BEAM_OFFSET = 4
LEG_RANGE_MM = 1682.0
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
        keys, BodyClearance(make_world(), BODY_RADIUS_MM), engine, make_body(CENTRE_LASER), SPEC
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
        assert ranges_mm[leg_beam_index] == pytest.approx(LEG_RANGE_MM, abs=RANGE_TOLERANCE_MM)
    # The centre beam goes through the middle of the 250 mm body circle. A body in the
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

    near_leg_range_mm = near_leg_x_mm - SPEC.leg_radius_mm - CENTRE_LASER.mount_x_mm
    assert ranges_mm[CENTRE_BEAM_INDEX] == pytest.approx(near_leg_range_mm, abs=RANGE_TOLERANCE_MM)
    # Every beam ends on the near leg or on the wall. None ends on the far leg.
    far_leg_range_mm = far_leg_x_mm - SPEC.leg_radius_mm - CENTRE_LASER.mount_x_mm
    on_far_leg = abs(ranges_mm - far_leg_range_mm) < SPEC.leg_radius_mm
    assert not on_far_leg.any()
