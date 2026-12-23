from collections.abc import Mapping, Sequence

from nuuops_sim.model import Detection, LaserScan, LocalizationEstimate, fault_names
from nuuops_sim.port import SensorFaultTarget, SensorPort, SimEnginePort
from nuuops_sim.service.laser_sensor import LaserSensor
from nuuops_sim.service.localization_score_model import LocalizationScoreModel


class RobotSensors(SensorPort, SensorFaultTarget):
    """All sensing of the robot. Tick step 8, after engine.step.

    The score comes from the first laser only: it is the wide navigation laser, and the
    second one is a floor laser that sees furniture legs the map does not hold.
    The localization pose is the engine true pose. ARNL tracks the true pose closely, a pose
    noise model is a later calibration item.
    """

    def __init__(
        self,
        lasers: Mapping[str, LaserSensor],
        score_model: LocalizationScoreModel,
        engine: SimEnginePort,
    ) -> None:
        if not lasers:
            msg = "the robot needs at least one laser"
            raise ValueError(msg)
        self._lasers = lasers
        self._score_model = score_model
        self._engine = engine
        self._score_laser_name = next(iter(lasers))

    def prime(self, stamp_us: int) -> None:
        """Takes one scan of each laser after engine reset, because navigation runs first."""
        for laser in self._lasers.values():
            laser.scan_now(stamp_us)
        self._update_score(dt_s=0.0)

    def step(self, dt_s: float, stamp_us: int) -> None:
        for laser in self._lasers.values():
            laser.step(dt_s, stamp_us)
        self._update_score(dt_s)

    def latest_scan(self, laser_name: str) -> LaserScan:
        return self._laser(laser_name).latest_scan()

    def localization(self) -> LocalizationEstimate:
        return self._score_model.estimate(self._engine.true_pose())

    def detections(self) -> Sequence[Detection]:
        return ()

    def force_localization_score(self, score: float, hold_s: float) -> None:
        self._score_model.force_score(score, hold_s)

    def blind_laser(self, laser_name: str, hold_s: float) -> None:
        self._laser(laser_name).blind(hold_s)

    def freeze_laser(self, laser_name: str, hold_s: float) -> None:
        self._laser(laser_name).freeze(hold_s)

    def active_fault_names(self) -> tuple[str, ...]:
        names = [fault_names.LOCALIZATION_FORCED] if self._score_model.is_forced else []
        blind_names = [
            fault_names.fault_name_for(fault_names.LASER_BLIND, laser_name)
            for laser_name, laser in self._lasers.items()
            if laser.is_blind
        ]
        return (*names, *blind_names)

    def _laser(self, laser_name: str) -> LaserSensor:
        if laser_name not in self._lasers:
            msg = f"unknown laser {laser_name!r}, known lasers: {sorted(self._lasers)}"
            raise KeyError(msg)
        return self._lasers[laser_name]

    def _update_score(self, dt_s: float) -> None:
        name = self._score_laser_name
        laser = self._lasers[name]
        self._score_model.update(laser.latest_scan(), laser.spec, self._engine.true_pose(), dt_s)
