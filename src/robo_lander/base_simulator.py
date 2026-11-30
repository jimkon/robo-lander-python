from abc import ABC, abstractmethod

from .collision import CollisionDetector
from .engine import Engine, StepResult
from .landers import Lander
from .misc import V
from .physics import LanderPhysics
from .settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings
from .sprites import load_collision_pixels
from .timeline import TimelineLogger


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
