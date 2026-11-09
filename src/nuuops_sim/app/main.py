import argparse
import asyncio
import logging
import os
import sys
from collections.abc import Sequence
from pathlib import Path

from nuuops_sim.api.control_api import DEFAULT_CONTROL_HOST
from nuuops_sim.app.run_mode import RunMode
from nuuops_sim.app.sim_application import SimApplication
from nuuops_sim.app.sim_options import SimOptions
from nuuops_sim.config.config_load_error import ConfigLoadError
from nuuops_sim.engine import RenderMode
from nuuops_sim.protocol.arcl_server import DEFAULT_ARCL_PORT
from nuuops_sim.scenario.scenario_result import ScenarioResult

ARCL_LOGIN_ENV_NAME = "NUUOPS_SIM_ARCL_PASSWORD"
# Development default for the loopback listener. The robot profile has no ARCL block, so
# the password comes from the environment or this value, and is never printed.
DEFAULT_ARCL_PASSWORD = "nuuops"  # noqa: S105
DEFAULT_ARCL_HOST = "127.0.0.1"
EXIT_CODE_INTERRUPTED = 130
EXIT_CODE_BAD_INPUT = 2
LOG_FORMAT = "%(levelname)s %(name)s: %(message)s"
# Relative to --root. No checks, so the robot waits for NuuOps until the sim is stopped.
DEFAULT_SCENARIO_PATH = Path("scenarios") / "idle.yaml"


def _parse_args(argv: Sequence[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="nuuops-sim",
        description="Simulated Omron LD-90 that speaks ARCL over TCP.",
    )
    parser.add_argument(
        "--scenario", type=Path, default=None, help=f"default: <root>/{DEFAULT_SCENARIO_PATH}"
    )
    parser.add_argument("--mode", type=RunMode, choices=list(RunMode), default=RunMode.REAL_TIME)
    parser.add_argument("--arcl-host", default=DEFAULT_ARCL_HOST)
    parser.add_argument("--arcl-port", type=int, default=DEFAULT_ARCL_PORT)
    parser.add_argument("--run-log", type=Path, default=None, help="default: runs/<scenario>.jsonl")
    parser.add_argument("--orion-url", default=None, help="enables the Orion-LD writer")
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
        "--root", type=Path, default=Path.cwd(), help="folder with profiles/, maps/ and runs/"
    )
    return parser.parse_args(argv)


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
    options = SimOptions(
        scenario_path=args.scenario or args.root / DEFAULT_SCENARIO_PATH,
        root_dir=args.root,
        mode=args.mode,
        arcl_host=args.arcl_host,
        arcl_port=args.arcl_port,
        arcl_password=os.environ.get(ARCL_LOGIN_ENV_NAME, DEFAULT_ARCL_PASSWORD),
        run_log_path=args.run_log,
        orion_url=args.orion_url,
        control_host=args.control_host,
        control_port=args.control_port,
        is_paused_at_start=args.start_paused,
        render_mode=args.render_mode,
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
