import itertools

import pytest

from nuuops_sim.model import ManualPersonSpec
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import LegOutlines
from nuuops_sim.service.leg_outlines import OUTLINES_PER_LEG

SPEC = ManualPersonSpec(body_radius_mm=355.0)
EVEN_SPEC = ManualPersonSpec(body_radius_mm=355.0, leg_size_variation=0.0, leg_unevenness=0.0)
AHEAD = 0
LEFT = 9


def make_outlines(spec=SPEC, seed=1):
    return LegOutlines(spec, SeedSource(seed).random_for("legs"))


def test_an_even_leg_is_an_oval_with_its_length_along_the_foot():
    radii_mm = make_outlines(EVEN_SPEC).for_step(0).radii_mm

    assert radii_mm[AHEAD] == pytest.approx(85.0)
    assert radii_mm[LEFT] == pytest.approx(70.0)


def test_no_leg_is_larger_than_the_spec_says():
    # The body circle is sized with this value. A larger leg could reach into a wall.
    for seed in range(200):
        outlines = make_outlines(seed=seed)
        for step_count in range(OUTLINES_PER_LEG):
            assert outlines.for_step(step_count).outer_radius_mm <= SPEC.leg_outer_radius_mm


def test_the_edge_differs_from_step_to_step_by_a_little():
    outlines = make_outlines()
    versions = [outlines.for_step(step_count).radii_mm for step_count in range(OUTLINES_PER_LEG)]

    for earlier, later in itertools.combinations(versions, 2):
        changes = [abs(b / a - 1.0) for a, b in zip(earlier, later, strict=True)]
        # Both edges are within the unevenness of one oval.
        limit = (1.0 + SPEC.leg_unevenness) / (1.0 - SPEC.leg_unevenness) - 1.0
        assert 0.01 < max(changes) <= limit


def test_the_same_step_gives_the_same_object():
    # The engine makes a new object for each new shape, so a shape made again each tick
    # would cost one for each leg and tick.
    outlines = make_outlines()

    assert outlines.for_step(1) is outlines.for_step(1 + OUTLINES_PER_LEG)


def test_the_seed_repeats_the_leg():
    assert make_outlines(seed=5).for_step(2) == make_outlines(seed=5).for_step(2)
    assert make_outlines(seed=5).for_step(2) != make_outlines(seed=6).for_step(2)
