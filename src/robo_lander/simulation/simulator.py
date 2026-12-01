import math
import time
from abc import ABC, abstractmethod
from concurrent.futures import Future
from collections.abc import Callable
from threading import Thread

from ..core.collision import CollisionDetector
from ..core.constants import MILLISECONDS_PER_SECOND, NANOSECONDS_PER_MILLISECOND
from ..core.engine import Engine, StepResult
from ..core.landers import Lander
from ..utils.geometry import V
from ..core.physics import LanderPhysics
from ..solutions.player import Pilot
from ..settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings
from ..utils.sprites import load_collision_pixels
from .timeline import TimelineLogger


DEFAULT_STEP_SECONDS = 0.01
DEFAULT_MAX_STEPS = 100_000


class BaseSimulator(ABC):
    """Shared flight and recording lifecycle for simulator runners."""

    def __init__(self, map_ref, *, settings: SimulatorSettings | None = None,
                 lander_settings: LanderSettings | None = None,
                 physics_settings: LanderPhysicsSettings | None = None,
                 collision_detector: CollisionDetector | None = None,
                 timeline_logger: TimelineLogger | None = None, output_path=None):
        if timeline_logger is not None and output_path is not None:
            raise ValueError("Supply either a timeline logger or an output path")
        self.map = map_ref
        self.timeline_logger = (
            timeline_logger if timeline_logger is not None else TimelineLogger.for_map(map_ref.name, output_path)
        )
        self.settings = settings if settings is not None else SimulatorSettings.from_toml()
        self.lander_settings = lander_settings if lander_settings is not None else LanderSettings.from_toml()
        physics_settings = physics_settings if physics_settings is not None else LanderPhysicsSettings.from_toml()
        gravity = map_ref.getGravity()
        physics = LanderPhysics(physics_settings.vehicle_mass, V(0, 0), gravity, settings=physics_settings)
        self.lander = Lander(
            map_ref.getStartingX(), map_ref.getStartingY(), gravity.getY(),
            self.settings.initial_fuel, physics,
            collision_pixels=load_collision_pixels(self.lander_settings),
            settings=self.lander_settings,
        )
        self.engine = Engine(map_ref, self.lander, settings=self.settings, collision_detector=collision_detector)
        self.player = None
        self.steps = 0
        self.simulation_time = 0.0
        self.last_result: StepResult | None = None
        self._recording_started = False
        self._closed = False

    def _start_recording(self):
        if not self._recording_started:
            self.timeline_logger.start(self.engine.snapshot())
            self._recording_started = True

    def step(self) -> StepResult | None:
        """Advance one flight step, or return None when the runner is paused."""
        if self._closed:
            raise RuntimeError("The simulation is closed")
        timing = self._next_step_timing()
        if timing is None:
            return None
        if self.player is None:
            raise RuntimeError("The player is still planning its route")
        dt, simulation_time = timing
        self._start_recording()
        action = self.player.control(self.engine.snapshot(), dt)
        result = self.engine.step(action, dt)
        self.timeline_logger.record(action, result, simulation_time)
        self.steps += 1
        self.simulation_time = simulation_time
        self.last_result = result
        return result

    @abstractmethod
    def _next_step_timing(self) -> tuple[float, float] | None:
        """Return the next delta and cumulative simulation time in seconds."""
        raise NotImplementedError

    @abstractmethod
    def run(self):
        """Run the simulation using this runner's scheduling strategy."""
        raise NotImplementedError

    def close(self):
        """Finalize the session's timeline."""
        if not self._closed:
            self._closed = True
            self.timeline_logger.close()
            if self._recording_started:
                from .replay import build_replay_html

                build_replay_html(self.timeline_logger.output_path,
                                  map_path=getattr(self.map, "name", None))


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


class TkSimulator(BaseSimulator):
    """Coordinate a real-time flight and expose commands for the desktop UI."""

    def __init__(self, map_ref, *, run_ui: Callable[["TkSimulator"], None],
                 settings: SimulatorSettings | None = None,
                 lander_settings: LanderSettings | None = None,
                 physics_settings: LanderPhysicsSettings | None = None, load_cached=True,
                 collision_detector: CollisionDetector | None = None,
                 timeline_logger: TimelineLogger | None = None, output_path=None):
        super().__init__(
            map_ref, settings=settings, lander_settings=lander_settings, physics_settings=physics_settings,
            collision_detector=collision_detector, timeline_logger=timeline_logger, output_path=output_path,
        )
        self._run_ui = run_ui
        self._load_cached = load_cached
        self.paused = True
        self.last_step_time = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        self.engine.refresh_collision()

    def start_planning(self, report: Callable[[str], None]) -> Future[Pilot]:
        planned = Future()

        def plan_route():
            try:
                player = Pilot(self.map, report, lander_settings=self.lander_settings,
                               load_cached=self._load_cached)
            except Exception as exc:
                planned.set_exception(exc)
            else:
                planned.set_result(player)

        Thread(target=plan_route, daemon=True).start()
        return planned

    def prepare_flight(self, player: Pilot):
        self._start_recording()
        self.player = player
        self.last_step_time = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND

    def run(self):
        try:
            self._run_ui(self)
        finally:
            self.close()

    def _next_step_timing(self):
        now = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        dt = (now - self.last_step_time) / MILLISECONDS_PER_SECOND
        self.last_step_time = now
        if self.paused:
            return None
        return dt, self.simulation_time + dt

    def step(self):
        result = super().step()
        if result is not None and result.events:
            self.paused = True
        return result

    def pause(self):
        if self.player is None or self.paused:
            return False
        self.paused = True
        return True

    def resume(self):
        if self.player is None or not self.paused:
            return False
        self.last_step_time = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        self.paused = False
        return True

    def reset(self):
        if self.player is None:
            return False
        lander = self.lander
        lander.setPosition(V(self.map.getStartingX(), self.map.getStartingY()))
        lander.setTheta(self.lander_settings.upright_angle, self.lander_settings.apply_immediately)
        lander.setFuel(self.settings.reset_fuel)
        lander.setIdle()
        lander.setThrottle(0, self.lander_settings.apply_immediately)
        self.engine.refresh_collision()
        self.paused = True
        return True


