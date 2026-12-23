import hashlib
import logging
from pathlib import Path

import pytest

from nuuops_sim.app import main as main_module
from nuuops_sim.app.main import (
    ARNET_PASSWORD_ENV_NAME,
    ARNET_USERNAME_ENV_NAME,
    DEFAULT_SCENARIO_PATH,
    EXIT_CODE_BAD_INPUT,
    MQTT_PASSWORD_ENV_NAME,
    MQTT_USERNAME_ENV_NAME,
    main,
)
from nuuops_sim.app.person_control import PersonControl
from nuuops_sim.app.sim_options import SimOptions
from nuuops_sim.config import ScenarioLoader
from nuuops_sim.engine import RenderMode

REPO_ROOT = Path(__file__).resolve().parents[3]


def _run_main_with_missing_scenario(tmp_path: Path) -> int:
    return main(["--scenario", str(tmp_path / "absent.yaml"), "--mode", "free_run"])


def test_missing_scenario_file_exits_with_bad_input_code(tmp_path: Path) -> None:
    assert _run_main_with_missing_scenario(tmp_path) == EXIT_CODE_BAD_INPUT


@pytest.fixture
def restored_root_logger():
    root = logging.getLogger()
    saved_level, saved_handlers = root.level, root.handlers[:]
    yield root
    root.handlers[:] = saved_handlers
    root.setLevel(saved_level)


def test_main_undoes_the_debug_root_logger_of_pysocialforce(
    tmp_path: Path, restored_root_logger: logging.Logger
) -> None:
    # pysocialforce sets the process root logger to DEBUG on import, so numba printed hundreds
    # of compiler lines and a caught TypingError traceback at every start.
    pysocialforce_handler = logging.StreamHandler()
    restored_root_logger.addHandler(pysocialforce_handler)
    restored_root_logger.setLevel(logging.DEBUG)

    _run_main_with_missing_scenario(tmp_path)

    assert restored_root_logger.level == logging.WARNING
    assert pysocialforce_handler not in restored_root_logger.handlers


@pytest.fixture
def restored_sim_logger():
    sim_logger = logging.getLogger("nuuops_sim")
    saved_level = sim_logger.level
    yield sim_logger
    sim_logger.setLevel(saved_level)


@pytest.mark.parametrize(
    ("extra_arguments", "expected_level"),
    [([], logging.INFO), (["--log-level", "debug"], logging.DEBUG)],
)
def test_log_level_streams_sim_logs_and_keeps_libraries_quiet(
    tmp_path: Path,
    restored_root_logger: logging.Logger,
    restored_sim_logger: logging.Logger,
    extra_arguments: list[str],
    expected_level: int,
) -> None:
    main(["--scenario", str(tmp_path / "absent.yaml"), *extra_arguments])

    assert restored_sim_logger.level == expected_level
    assert restored_root_logger.level == logging.WARNING


def test_bad_log_level_is_rejected(tmp_path: Path) -> None:
    with pytest.raises(SystemExit):
        main(["--scenario", str(tmp_path / "absent.yaml"), "--log-level", "loud"])


def _recorder_of(seen_options: list[SimOptions]) -> type:
    """Stands in for SimApplication: keeps the options and fails start like a missing file."""

    class OptionsRecorder:
        def __init__(self, options: SimOptions) -> None:
            seen_options.append(options)

        async def run(self) -> None:
            raise OSError

    return OptionsRecorder


@pytest.mark.parametrize(
    ("extra_arguments", "expected_mode"),
    [([], RenderMode.HEADLESS), (["--view"], RenderMode.WINDOW)],
)
def test_view_flag_opens_the_window_only_when_given(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    extra_arguments: list[str],
    expected_mode: RenderMode,
) -> None:
    # Docker and CI have no display, so the window must stay off by default.
    seen_options: list[SimOptions] = []
    monkeypatch.setattr(main_module, "SimApplication", _recorder_of(seen_options))

    main(["--scenario", str(tmp_path / "any.yaml"), *extra_arguments])

    assert seen_options[0].render_mode is expected_mode


@pytest.mark.parametrize(
    ("extra_arguments", "expected_control"),
    [
        (["--view"], PersonControl.AUTOMATIC),
        (["--view", "--manual-person"], PersonControl.MANUAL),
    ],
)
def test_manual_person_flag_gives_the_arrows_to_the_person(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    extra_arguments: list[str],
    expected_control: PersonControl,
) -> None:
    # Existing runs must keep the wandering people and both robot key sets by default.
    seen_options: list[SimOptions] = []
    monkeypatch.setattr(main_module, "SimApplication", _recorder_of(seen_options))

    main(["--scenario", str(tmp_path / "any.yaml"), *extra_arguments])

    assert seen_options[0].person_control is expected_control


def test_manual_person_without_the_window_is_refused(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    # A person is placed with a click and walked with keys. Without the window the run
    # would start with a mode that can do nothing, so it must not start.
    seen_options: list[SimOptions] = []
    monkeypatch.setattr(main_module, "SimApplication", _recorder_of(seen_options))

    exit_code = main(["--scenario", str(tmp_path / "any.yaml"), "--manual-person"])

    assert exit_code == EXIT_CODE_BAD_INPUT
    assert "--manual-person needs --view" in capsys.readouterr().err
    assert seen_options == []


@pytest.mark.parametrize(
    ("extra_arguments", "expected_trail_s"),
    [([], 300.0), (["--trail-minutes", "2"], 120.0), (["--trail-minutes", "0.5"], 30.0)],
)
def test_trail_minutes_sets_the_trail_time(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    extra_arguments: list[str],
    expected_trail_s: float,
) -> None:
    seen_options: list[SimOptions] = []
    monkeypatch.setattr(main_module, "SimApplication", _recorder_of(seen_options))

    main(["--scenario", str(tmp_path / "any.yaml"), *extra_arguments])

    assert seen_options[0].trail_s == expected_trail_s


@pytest.mark.parametrize("minutes", ["0", "-1", "inf", "nan", "five"])
def test_bad_trail_minutes_exits_with_bad_input_code(tmp_path: Path, minutes: str) -> None:
    with pytest.raises(SystemExit) as stopped:
        main(["--scenario", str(tmp_path / "any.yaml"), "--trail-minutes", minutes])

    assert stopped.value.code == EXIT_CODE_BAD_INPUT


def test_scenario_defaults_to_the_idle_scenario_under_root(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The idle scenario has no checks, so NuuOps drives the robot until the sim is stopped.
    seen_options: list[SimOptions] = []
    monkeypatch.setattr(main_module, "SimApplication", _recorder_of(seen_options))

    main(["--root", str(tmp_path)])

    assert seen_options[0].scenario_path == tmp_path / "scenarios" / "idle.yaml"


def test_shipped_idle_scenario_runs_until_stopped() -> None:
    spec = ScenarioLoader().load(REPO_ROOT / DEFAULT_SCENARIO_PATH)

    assert spec.checks == ()
    assert spec.commands == ()


MQTT_SECRET = "from-the-environment"  # noqa: S105


def _set_mqtt_login(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv(MQTT_USERNAME_ENV_NAME, "sim")
    monkeypatch.setenv(MQTT_PASSWORD_ENV_NAME, MQTT_SECRET)


def test_mqtt_is_off_without_the_url(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    seen_options: list[SimOptions] = []
    monkeypatch.setattr(main_module, "SimApplication", _recorder_of(seen_options))

    main(["--root", str(tmp_path)])

    assert seen_options[0].mqtt_settings is None


def test_mqtt_login_comes_from_the_environment(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # ps shows CLI arguments, so the password is never one.
    _set_mqtt_login(monkeypatch)
    seen_options: list[SimOptions] = []
    monkeypatch.setattr(main_module, "SimApplication", _recorder_of(seen_options))

    default_ca = tmp_path / "docker" / "mqtt" / "secrets" / "ca.crt"
    default_ca.parent.mkdir(parents=True)
    default_ca.touch()

    main(["--root", str(tmp_path), "--mqtt-url", "mqtts://127.0.0.1:18883"])

    settings = seen_options[0].mqtt_settings
    assert settings is not None
    assert (settings.username, settings.password) == ("sim", MQTT_SECRET)
    assert settings.port == 18883
    assert settings.ca_file == default_ca


@pytest.mark.parametrize("missing_name", [MQTT_USERNAME_ENV_NAME, MQTT_PASSWORD_ENV_NAME])
def test_mqtt_url_without_login_exits_with_bad_input_code(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    missing_name: str,
) -> None:
    _set_mqtt_login(monkeypatch)
    monkeypatch.delenv(missing_name)

    exit_code = main(["--root", str(tmp_path), "--mqtt-url", "mqtts://127.0.0.1"])

    assert exit_code == EXIT_CODE_BAD_INPUT
    assert missing_name in capsys.readouterr().err


def test_bad_mqtt_url_exits_with_bad_input_code(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    _set_mqtt_login(monkeypatch)

    exit_code = main(["--root", str(tmp_path), "--mqtt-url", "mqtt://127.0.0.1:1883"])

    assert exit_code == EXIT_CODE_BAD_INPUT
    assert "mqtts://" in capsys.readouterr().err


def test_missing_mqtt_ca_file_exits_with_bad_input_code(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    _set_mqtt_login(monkeypatch)
    missing_ca = tmp_path / "no-ca.crt"

    exit_code = main(
        [
            "--root",
            str(tmp_path),
            "--mqtt-url",
            "mqtts://127.0.0.1",
            "--mqtt-ca-file",
            str(missing_ca),
        ]
    )

    assert exit_code == EXIT_CODE_BAD_INPUT
    assert str(missing_ca) in capsys.readouterr().err


ARNET_SECRET = "arnet-from-the-environment"  # noqa: S105


def _set_arnet_login(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv(ARNET_USERNAME_ENV_NAME, "sim")
    monkeypatch.setenv(ARNET_PASSWORD_ENV_NAME, ARNET_SECRET)


def test_arnet_server_is_off_without_its_port_option(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The login in the environment alone must not open a port.
    _set_arnet_login(monkeypatch)
    seen_options: list[SimOptions] = []
    monkeypatch.setattr(main_module, "SimApplication", _recorder_of(seen_options))

    main(["--root", str(tmp_path)])

    assert seen_options[0].arnet_settings is None


def test_arnet_login_comes_from_the_environment_and_the_host_is_loopback(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    _set_arnet_login(monkeypatch)
    seen_options: list[SimOptions] = []
    monkeypatch.setattr(main_module, "SimApplication", _recorder_of(seen_options))

    main(["--root", str(tmp_path), "--arnet-port", "17272"])

    settings = seen_options[0].arnet_settings
    assert settings is not None
    assert (settings.host, settings.port) == ("127.0.0.1", 17272)
    digest = hashlib.md5(f"salt{ARNET_SECRET}".encode(), usedforsecurity=False).digest()
    assert settings.credentials.matches("sim", "salt", digest)
    assert ARNET_SECRET not in repr(seen_options[0])


@pytest.mark.parametrize("missing_name", [ARNET_USERNAME_ENV_NAME, ARNET_PASSWORD_ENV_NAME])
def test_arnet_port_without_login_exits_with_bad_input_code(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    missing_name: str,
) -> None:
    _set_arnet_login(monkeypatch)
    monkeypatch.delenv(missing_name)

    exit_code = main(["--root", str(tmp_path), "--arnet-port", "17272"])

    assert exit_code == EXIT_CODE_BAD_INPUT
    assert missing_name in capsys.readouterr().err


def test_arnet_port_outside_the_tcp_range_exits_with_bad_input_code(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    _set_arnet_login(monkeypatch)

    exit_code = main(["--root", str(tmp_path), "--arnet-port", "70000"])

    assert exit_code == EXIT_CODE_BAD_INPUT
    assert "70000" in capsys.readouterr().err


def test_help_names_the_environment_variables_of_the_arnet_login(
    capsys: pytest.CaptureFixture[str],
) -> None:
    # The login has no option, so the help text is where an operator learns the names.
    with pytest.raises(SystemExit):
        main(["--help"])

    help_text = " ".join(capsys.readouterr().out.split())
    assert ARNET_USERNAME_ENV_NAME in help_text
    assert ARNET_PASSWORD_ENV_NAME in help_text
