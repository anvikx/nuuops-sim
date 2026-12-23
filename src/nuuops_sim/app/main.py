import argparse
import asyncio
import logging
import math
import os
import sys
from collections.abc import Sequence
from pathlib import Path

from nuuops_sim.api.control_api import DEFAULT_CONTROL_HOST
from nuuops_sim.app.person_control import PersonControl
from nuuops_sim.app.run_mode import RunMode
from nuuops_sim.app.sim_application import SimApplication
from nuuops_sim.app.sim_options import SimOptions
from nuuops_sim.config.config_load_error import ConfigLoadError
from nuuops_sim.engine import DEFAULT_TRAIL_S, RenderMode
from nuuops_sim.protocol.arcl_server import DEFAULT_ARCL_PORT
from nuuops_sim.protocol.arnet_credentials import ArnetCredentials
from nuuops_sim.protocol.arnet_settings import ArnetSettings
from nuuops_sim.protocol.mqtt_settings import MqttSettings
from nuuops_sim.scenario.scenario_result import ScenarioResult

ARCL_LOGIN_ENV_NAME = "NUUOPS_SIM_ARCL_PASSWORD"
# Development default for the loopback listener. The robot profile has no ARCL block, so
# the password comes from the environment or this value, and is never printed.
DEFAULT_ARCL_PASSWORD = "nuuops"  # noqa: S105
# Environment only, never CLI arguments: ps shows arguments. No default, the broker has no
# development login.
MQTT_USERNAME_ENV_NAME = "NUUOPS_SIM_MQTT_USERNAME"
MQTT_PASSWORD_ENV_NAME = "NUUOPS_SIM_MQTT_PASSWORD"  # noqa: S105
# Relative to --root. docker/mqtt/make-secrets.sh writes it.
DEFAULT_MQTT_CA_PATH = Path("docker") / "mqtt" / "secrets" / "ca.crt"
DEFAULT_ARCL_HOST = "127.0.0.1"
# Environment only, as for MQTT. No default: the sim never uses a login nobody chose, and
# never the login of the robot.
ARNET_USERNAME_ENV_NAME = "NUUOPS_SIM_ARNET_USERNAME"
ARNET_PASSWORD_ENV_NAME = "NUUOPS_SIM_ARNET_PASSWORD"  # noqa: S105
DEFAULT_ARNET_HOST = "127.0.0.1"
EXIT_CODE_INTERRUPTED = 130
EXIT_CODE_BAD_INPUT = 2
LOG_FORMAT = "%(asctime)s %(levelname)s %(name)s: %(message)s"
# The level applies to the sim loggers only. Libraries stay at WARNING, at INFO they flood.
SIM_LOGGER_NAME = "nuuops_sim"
LOG_LEVELS = ("DEBUG", "INFO", "WARNING", "ERROR")
DEFAULT_LOG_LEVEL = "INFO"
# Relative to --root. No checks, so the robot waits for NuuOps until the sim is stopped.
DEFAULT_SCENARIO_PATH = Path("scenarios") / "idle.yaml"
SECONDS_PER_MINUTE = 60


def _trail_minutes(text: str) -> float:
    minutes = float(text)
    if not 0 < minutes < math.inf:
        msg = f"must be a positive number of minutes, got {text}"
        raise argparse.ArgumentTypeError(msg)
    return minutes


def _parse_args(argv: Sequence[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="nuuops-sim",
        description="Simulated Omron LD-90 that speaks ARCL over TCP.",
    )
    parser.add_argument(
        "--scenario", type=Path, default=None, help=f"default: <root>/{DEFAULT_SCENARIO_PATH}"
    )
    parser.add_argument("--mode", type=RunMode, choices=list(RunMode), default=RunMode.REAL_TIME)
    parser.add_argument(
        "--log-level",
        type=str.upper,
        choices=LOG_LEVELS,
        default=DEFAULT_LOG_LEVEL,
        help="sim log lines on stderr. DEBUG adds status polls and replies",
    )
    parser.add_argument("--arcl-host", default=DEFAULT_ARCL_HOST)
    parser.add_argument("--arcl-port", type=int, default=DEFAULT_ARCL_PORT)
    parser.add_argument(
        "--arnet-port",
        type=int,
        default=None,
        help="enables the ArNetworking scan server (the robot uses 7272), login from"
        f" {ARNET_USERNAME_ENV_NAME} and {ARNET_PASSWORD_ENV_NAME}",
    )
    parser.add_argument("--arnet-host", default=DEFAULT_ARNET_HOST)
    parser.add_argument("--run-log", type=Path, default=None, help="default: runs/<scenario>.jsonl")
    parser.add_argument("--orion-url", default=None, help="enables the Orion-LD writer")
    parser.add_argument(
        "--mqtt-url",
        default=None,
        help=f"enables MQTT telemetry, mqtts://host[:port], login from {MQTT_USERNAME_ENV_NAME}"
        f" and {MQTT_PASSWORD_ENV_NAME}",
    )
    parser.add_argument(
        "--mqtt-ca-file", type=Path, default=None, help=f"default: <root>/{DEFAULT_MQTT_CA_PATH}"
    )
    parser.add_argument(
        "--control-port",
        type=int,
        default=None,
        help="enables the HTTP control API (no auth: keep it on loopback)",
    )
    parser.add_argument("--control-host", default=DEFAULT_CONTROL_HOST)
    parser.add_argument(
        "--start-paused", action="store_true", help="wait for POST /resume or /step to begin"
    )
    parser.add_argument(
        "--view",
        dest="render_mode",
        action="store_const",
        const=RenderMode.WINDOW,
        default=RenderMode.HEADLESS,
        help="show the IR-SIM window, W S A D drive when idle (needs a display)",
    )
    parser.add_argument(
        "--manual-person",
        dest="person_control",
        action="store_const",
        const=PersonControl.MANUAL,
        default=PersonControl.AUTOMATIC,
        help="with --view: Add person places one person and the arrow keys walk it. The keys"
        " drive the robot only while no person is placed",
    )
    parser.add_argument(
        "--trail-minutes",
        type=_trail_minutes,
        default=DEFAULT_TRAIL_S / SECONDS_PER_MINUTE,
        help="how much robot travel the window trail shows (default: %(default)g)",
    )
    parser.add_argument(
        "--root", type=Path, default=Path.cwd(), help="folder with profiles/, maps/ and runs/"
    )
    return parser.parse_args(argv)


def _mqtt_settings(args: argparse.Namespace) -> MqttSettings | None:
    """Raises ValueError for a bad URL, a missing login or CA file, so no run starts half set up."""
    if args.mqtt_url is None:
        return None
    username = os.environ.get(MQTT_USERNAME_ENV_NAME)
    password = os.environ.get(MQTT_PASSWORD_ENV_NAME)
    if not username or not password:
        msg = f"--mqtt-url needs {MQTT_USERNAME_ENV_NAME} and {MQTT_PASSWORD_ENV_NAME}"
        raise ValueError(msg)
    ca_file = args.mqtt_ca_file or args.root / DEFAULT_MQTT_CA_PATH
    settings = MqttSettings.from_url(args.mqtt_url, username, password, ca_file)
    if not ca_file.is_file():
        msg = f"MQTT CA file {ca_file} not found, run docker/mqtt/make-secrets.sh"
        raise ValueError(msg)
    return settings


def _arnet_settings(args: argparse.Namespace) -> ArnetSettings | None:
    """Raises ValueError for a missing login or a bad port, so no run starts half set up."""
    if args.arnet_port is None:
        return None
    username = os.environ.get(ARNET_USERNAME_ENV_NAME)
    password = os.environ.get(ARNET_PASSWORD_ENV_NAME)
    if not username or not password:
        msg = f"--arnet-port needs {ARNET_USERNAME_ENV_NAME} and {ARNET_PASSWORD_ENV_NAME}"
        raise ValueError(msg)
    return ArnetSettings(args.arnet_host, args.arnet_port, ArnetCredentials(username, password))


def _person_control(args: argparse.Namespace) -> PersonControl:
    """Raises ValueError for --manual-person with no window, where no person can be placed."""
    person_control: PersonControl = args.person_control
    if person_control is PersonControl.MANUAL and args.render_mode is not RenderMode.WINDOW:
        msg = "--manual-person needs --view"
        raise ValueError(msg)
    return person_control


def _summary(result: ScenarioResult) -> str:
    lines = [f"scenario {result.scenario_name}"]
    for outcome in result.outcomes:
        status = "PASS" if outcome.is_passed else f"FAIL ({outcome.reason})"
        lines.append(f"  {outcome.check_name}: {status}")
    if not result.outcomes:
        lines.append("  no check decided")
    return "\n".join(lines) + "\n"


def _reset_logging() -> None:
    # pysocialforce sets the process root logger to DEBUG with its own stderr handler on import
    # (its utils/logging.py asks for "root"), so numba printed its whole compiler trace at
    # start. force=True also closes that handler and its file.log handle.
    logging.basicConfig(level=logging.WARNING, format=LOG_FORMAT, force=True)


def main(argv: Sequence[str] | None = None) -> int:
    _reset_logging()
    args = _parse_args(argv)
    logging.getLogger(SIM_LOGGER_NAME).setLevel(args.log_level)
    try:
        mqtt_settings = _mqtt_settings(args)
        arnet_settings = _arnet_settings(args)
        person_control = _person_control(args)
    except ValueError as error:
        sys.stderr.write(f"cannot start: {error}\n")
        return EXIT_CODE_BAD_INPUT
    options = SimOptions(
        scenario_path=args.scenario or args.root / DEFAULT_SCENARIO_PATH,
        root_dir=args.root,
        mode=args.mode,
        arcl_host=args.arcl_host,
        arcl_port=args.arcl_port,
        arcl_password=os.environ.get(ARCL_LOGIN_ENV_NAME, DEFAULT_ARCL_PASSWORD),
        run_log_path=args.run_log,
        orion_url=args.orion_url,
        mqtt_settings=mqtt_settings,
        arnet_settings=arnet_settings,
        control_host=args.control_host,
        control_port=args.control_port,
        is_paused_at_start=args.start_paused,
        render_mode=args.render_mode,
        trail_s=args.trail_minutes * SECONDS_PER_MINUTE,
        person_control=person_control,
    )
    try:
        result = asyncio.run(SimApplication(options).run())
    except KeyboardInterrupt:
        # asyncio.run cancelled the run first, so the server and the log are already closed.
        sys.stderr.write("interrupted\n")
        return EXIT_CODE_INTERRUPTED
    except (ConfigLoadError, OSError) as error:
        sys.stderr.write(f"cannot start: {error}\n")
        return EXIT_CODE_BAD_INPUT
    sys.stdout.write(_summary(result))
    return result.exit_code()
