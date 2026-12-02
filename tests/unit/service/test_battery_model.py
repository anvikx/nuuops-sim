import pytest

from nuuops_sim.service.battery_model import BatteryModel

LOW_WARNING_PERCENT = 20.0


def build(initial_percent=50.0):
    return BatteryModel(
        LOW_WARNING_PERCENT,
        initial_percent=initial_percent,
        drain_percent_per_m=0.1,
        idle_drain_percent_per_s=0.01,
        charge_percent_per_s=0.5,
    )


def test_default_start_is_dock_reading():
    assert BatteryModel(LOW_WARNING_PERCENT).state_of_charge_percent == 94.7


def test_drain_per_metre_travelled():
    battery = build()
    battery.step(0.0, 10_000.0)
    assert battery.state_of_charge_percent == pytest.approx(49.0)


def test_idle_drain_per_second():
    battery = build()
    battery.step(100.0, 0.0)
    assert battery.state_of_charge_percent == pytest.approx(49.0)


def test_charges_while_docked_and_ignores_drain():
    battery = build()
    battery.is_docked = True
    battery.step(10.0, 0.0)
    assert battery.state_of_charge_percent == pytest.approx(55.0)


def test_charge_clamps_at_full():
    battery = build(99.0)
    battery.is_docked = True
    battery.step(100.0, 0.0)
    assert battery.state_of_charge_percent == 100.0


def test_drain_clamps_at_empty():
    battery = build(1.0)
    battery.step(0.0, 1_000_000.0)
    assert battery.state_of_charge_percent == 0.0


def test_initial_value_is_clamped():
    assert build(150.0).state_of_charge_percent == 100.0


def test_low_warning_at_threshold():
    battery = build(20.0)
    assert not battery.is_low
    battery.step(1.0, 0.0)
    assert battery.is_low


REFILL_PERCENT = 30.0


def build_refilling(initial_percent):
    return BatteryModel(
        LOW_WARNING_PERCENT,
        initial_percent=initial_percent,
        drain_percent_per_m=0.1,
        idle_drain_percent_per_s=0.01,
        charge_percent_per_s=0.5,
        refill_percent=REFILL_PERCENT,
    )


def test_refills_to_full_when_drained_to_refill_level():
    # Long runs must not end on an empty battery, so the sim fills it up at the refill level.
    battery = build_refilling(30.5)
    battery.step(50.0, 0.0)
    assert battery.state_of_charge_percent == 100.0


def test_drains_normally_above_refill_level():
    battery = build_refilling(50.0)
    battery.step(100.0, 0.0)
    assert battery.state_of_charge_percent == pytest.approx(49.0)


def test_no_refill_without_refill_level():
    # Without a refill level the battery drains to empty, as on the robot.
    battery = build(30.5)
    battery.step(50.0, 0.0)
    assert battery.state_of_charge_percent == pytest.approx(30.0)
