import subprocess
import sys

from nuuops_sim.runtime import SeedSource

SNIPPET = (
    "from nuuops_sim.runtime import SeedSource;"
    "print(SeedSource(7).random_for('laser').integers(0, 10**9, 3).tolist())"
)


def draw(source, name):
    return source.random_for(name).integers(0, 10**9, 3).tolist()


def test_same_seed_and_name_match():
    assert draw(SeedSource(7), "laser") == draw(SeedSource(7), "laser")


def test_other_name_or_seed_differs():
    assert draw(SeedSource(7), "laser") != draw(SeedSource(7), "people")
    assert draw(SeedSource(7), "laser") != draw(SeedSource(8), "laser")


def test_new_component_does_not_shift_existing_stream():
    lone = SeedSource(7)
    busy = SeedSource(7)
    busy.random_for("people").random()
    assert draw(lone, "laser") == draw(busy, "laser")


def test_cached_generator_continues():
    source = SeedSource(7)
    assert source.random_for("laser") is source.random_for("laser")
    first = draw(source, "laser")
    assert draw(source, "laser") != first


def test_stable_across_processes():
    runs = {
        subprocess.run(  # noqa: S603
            [sys.executable, "-c", SNIPPET],
            capture_output=True,
            text=True,
            check=True,
            env={"PYTHONHASHSEED": str(salt)},
        ).stdout
        for salt in (1, 2)
    }
    assert len(runs) == 1
    assert runs.pop().strip() == str(draw(SeedSource(7), "laser"))
