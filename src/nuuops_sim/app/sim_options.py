from dataclasses import dataclass, field
from pathlib import Path

from nuuops_sim.api.control_api import DEFAULT_CONTROL_HOST
from nuuops_sim.app.person_control import PersonControl
from nuuops_sim.app.run_mode import RunMode
from nuuops_sim.engine import DEFAULT_TRAIL_S, RenderMode
from nuuops_sim.protocol.arnet_settings import ArnetSettings
from nuuops_sim.protocol.mqtt_settings import MqttSettings


@dataclass(frozen=True, slots=True)
class SimOptions:
    """Everything the command line decides. Profile and map are found by name under root_dir."""

    scenario_path: Path
    root_dir: Path
    mode: RunMode
    arcl_host: str
    arcl_port: int
    # repr=False: a logged or printed option set must never show the password.
    arcl_password: str = field(repr=False)
    run_log_path: Path | None = None
    orion_url: str | None = None
    mqtt_settings: MqttSettings | None = None
    # The ArNetworking server is off unless settings are given.
    arnet_settings: ArnetSettings | None = None
    # The control API has no auth: it is off unless a port is given, and binds to loopback.
    control_host: str = DEFAULT_CONTROL_HOST
    control_port: int | None = None
    is_paused_at_start: bool = False
    render_mode: RenderMode = RenderMode.HEADLESS
    trail_s: float = DEFAULT_TRAIL_S
    # MANUAL acts only with the sim window: Add person places one person that the arrow keys
    # walk, and no key drives the robot.
    person_control: PersonControl = PersonControl.AUTOMATIC
