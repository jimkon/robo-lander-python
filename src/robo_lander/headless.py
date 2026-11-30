import math

from .base_simulator import BaseSimulator
from .collision import CollisionDetector
from .player import Pilot
from .settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings
from .timeline import TimelineLogger


DEFAULT_STEP_SECONDS = 0.01
DEFAULT_MAX_STEPS = 30_000


class HeadlessSimulator(BaseSimulator):
    """Advance a flight at a fixed time step without a window."""

    def __init__(self, map_ref, *, dt=DEFAULT_STEP_SECONDS, max_steps=DEFAULT_MAX_STEPS,
                 load_cached=True, report=print, settings: SimulatorSettings | None = None,
                 lander_settings: LanderSettings | None = None,
                 physics_settings: LanderPhysicsSettings | None = None,
                 collision_detector: CollisionDetector | None = None,
                 timeline_logger: TimelineLogger | None = None, output_path=None):
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("dt must be a positive, finite number of seconds")
        if max_steps < 1:
            raise ValueError("max_steps must be at least 1")
        super().__init__(
            map_ref, settings=settings, lander_settings=lander_settings, physics_settings=physics_settings,
            collision_detector=collision_detector, timeline_logger=timeline_logger, output_path=output_path,
        )
        self.dt = dt
        self.max_steps = max_steps
        self.player = Pilot(map_ref, report, lander_settings=self.lander_settings, load_cached=load_cached)

    def _next_step_timing(self):
        return self.dt, (self.steps + 1) * self.dt

    def run(self):
        try:
            while self.steps < self.max_steps and not (self.last_result and self.last_result.events):
                self.step()
            if self.last_result and self.last_result.events:
                return self.last_result.events[0]
            return "step_limit"
        finally:
            self.close()
