from pathlib import Path

import pytest

from nuuops_sim.protocol.mqtt_settings import MqttSettings

CA_FILE = Path("ca.crt")
SECRET = "s3cret-value"  # noqa: S105


def _parse(url: str) -> MqttSettings:
    return MqttSettings.from_url(url, "sim", SECRET, CA_FILE)


def test_port_defaults_to_mqtts() -> None:
    settings = _parse("mqtts://127.0.0.1")

    assert (settings.host, settings.port) == ("127.0.0.1", 8883)
    assert settings.broker_address() == "127.0.0.1:8883"


def test_explicit_port_is_kept() -> None:
    assert _parse("mqtts://localhost:18883/").port == 18883


@pytest.mark.parametrize(
    ("url", "reason"),
    [
        ("mqtt://127.0.0.1:1883", "mqtts://"),
        ("ssl://127.0.0.1:8883", "mqtts://"),
        ("mqtts://user:pw@127.0.0.1", "credentials"),
        ("mqtts://127.0.0.1/topic", "host"),
        ("mqtts://", "host"),
    ],
)
def test_bad_url_is_refused(url: str, reason: str) -> None:
    with pytest.raises(ValueError, match=reason):
        _parse(url)


def test_password_stays_out_of_repr() -> None:
    # Options and errors can reach the log, the password must not.
    assert SECRET not in repr(_parse("mqtts://127.0.0.1"))


@pytest.mark.parametrize("url", ["mqtt://bob:hunter2@127.0.0.1", "mqtts://bob:hunter2@127.0.0.1"])
def test_refused_url_error_never_shows_the_login(url: str) -> None:
    with pytest.raises(ValueError, match="MQTT URL") as error:
        _parse(url)

    assert "hunter2" not in str(error.value)
    assert "bob" not in str(error.value)
