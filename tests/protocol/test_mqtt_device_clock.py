from datetime import UTC, datetime, timedelta

import pytest

from nuuops_sim.protocol.mqtt_device_clock import MqttDeviceClock

WALL_START = datetime(2026, 11, 9, 10, 0, 0, tzinfo=UTC)
WALL_START_MS = int(WALL_START.timestamp() * 1000)


class ManualWallClock:
    def __init__(self) -> None:
        self.now = WALL_START

    def __call__(self) -> datetime:
        return self.now


def test_stamp_is_wall_time_in_epoch_ms() -> None:
    wall = ManualWallClock()
    wall.now += timedelta(milliseconds=1.7)

    assert MqttDeviceClock(wall).stamp_ms("pose") == WALL_START_MS + 1


def test_stamps_within_one_wall_ms_still_rise_per_topic() -> None:
    # NuuOps drops a message whose upd is not after the last one, and free run sends many per ms.
    clock = MqttDeviceClock(ManualWallClock())

    stamps = [clock.stamp_ms("pose") for _ in range(3)]

    assert stamps == [WALL_START_MS, WALL_START_MS + 1, WALL_START_MS + 2]
    assert clock.stamp_ms("status") == WALL_START_MS


def test_step_back_moves_the_stamps_back() -> None:
    clock = MqttDeviceClock(ManualWallClock())
    clock.stamp_ms("pose")

    clock.step_back(500)

    assert clock.stamp_ms("pose") == WALL_START_MS - 500


@pytest.mark.parametrize("step_ms", [0, -5])
def test_step_back_must_be_positive(step_ms: int) -> None:
    with pytest.raises(ValueError, match="step_ms"):
        MqttDeviceClock(ManualWallClock()).step_back(step_ms)
