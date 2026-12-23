import asyncio

from nuuops_sim.log.run_log_writer import RunLogWriter
from nuuops_sim.runtime.pacer import Pacer
from nuuops_sim.runtime.scenario_hooks import ScenarioHooks
from nuuops_sim.runtime.sim_clock import US_PER_SECOND, SimClock
from nuuops_sim.runtime.tick_participants import TickParticipants

TICK_RECORD_TYPE = "tick"
# A draw added about 45 ms to a tick on the robomo map (Agg, measured 2026-12-02), so a draw on
# every tick made the tick longer than its 100 ms period. Every 2nd tick gives 5 frames per second.
TICKS_PER_FRAME = 2


class SimRuntime:
    """Fixed order tick loop on one asyncio task. A tick exception ends run() and propagates."""

    def __init__(
        self,
        clock: SimClock,
        pacer: Pacer,
        participants: TickParticipants,
        scenario: ScenarioHooks,
        run_log: RunLogWriter,
    ) -> None:
        self._clock = clock
        self._pacer = pacer
        self._parts = participants
        self._scenario = scenario
        self._run_log = run_log
        self._is_primed = False
        self._is_stopped = False
        self._is_running = asyncio.Event()
        self._is_running.set()

    async def run(self) -> None:
        self._prime_once()
        while True:
            await self._is_running.wait()
            # stop() sets the event too, so a paused run wakes up and ends here.
            if self._is_stopped:
                return
            self._tick()
            if self._scenario.is_finished(self._clock.now_us()):
                return
            await self._pacer.wait_until(self._clock.now_us())

    def stop(self) -> None:
        self._is_stopped = True
        self._is_running.set()

    def pause(self) -> None:
        self._is_running.clear()
        # No tick samples the keys in a pause, so a key held now would still count at the
        # resume or at a single step, and walk the person or drive the robot with nobody
        # at the keys.
        if self._parts.person_move_input is not None:
            self._parts.person_move_input.release()

    def resume(self) -> None:
        self._is_running.set()

    def is_paused(self) -> bool:
        return not self._is_running.is_set()

    def step_once(self) -> None:
        if self._is_running.is_set():
            msg = "step_once needs a paused runtime"
            raise RuntimeError(msg)
        self._prime_once()
        self._tick()

    def _prime_once(self) -> None:
        if self._is_primed:
            return
        self._is_primed = True
        self._parts.sensors.prime(self._clock.now_us())

    def _tick(self) -> None:
        parts = self._parts
        dt_s = self._clock.tick_us() / US_PER_SECOND
        now_us = self._clock.advance()

        self._scenario.apply_due_faults(now_us)
        for queued in parts.inbox.drain():
            parts.executor.execute(queued.session_id, queued.command)
        # After the commands, so a goto in this tick takes control from held keys.
        if parts.manual_driver is not None:
            parts.manual_driver.step()

        parts.obstacles.step(dt_s)
        parts.engine.set_obstacle_poses(parts.obstacles.obstacle_poses())
        parts.navigation.step(dt_s)
        parts.body.step(dt_s)
        parts.engine.step(dt_s)
        parts.sensors.step(dt_s, now_us)
        for stepper in parts.after_sensors:
            stepper.step(dt_s)

        parts.navigation.post_step()
        parts.server.flush(now_us)
        self._write_tick_record(now_us)
        self._scenario.evaluate_checks(now_us)
        # Last, because a draw blocks the event loop: the replies of this tick are already out.
        if parts.frame_drawer is not None and self._clock.tick_count() % TICKS_PER_FRAME == 0:
            parts.frame_drawer.draw_frame()

    def _write_tick_record(self, now_us: int) -> None:
        pose = self._parts.engine.true_pose()
        self._run_log.write(
            TICK_RECORD_TYPE,
            now_us,
            {
                "tick_count": self._clock.tick_count(),
                "x_mm": pose.x_mm,
                "y_mm": pose.y_mm,
                "heading_deg": pose.heading_deg,
            },
        )
