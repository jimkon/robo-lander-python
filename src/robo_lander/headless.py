import math

from .collision import CollisionDetector
from .engine import Engine, StepResult
from .landers import Lander
from .misc import V
from .physics import LanderPhysics
from .player import Pilot
from .settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings
from .sprites import load_collision_pixels
from .timeline import TimelineLogger


DEFAULT_STEP_SECONDS = 0.01
DEFAULT_MAX_STEPS = 30_000


def run_headless(map_ref, output_path=None, *, dt, max_steps, load_cached=True, report=print,
                 collision_detector: CollisionDetector | None = None,
                 timeline_logger: TimelineLogger | None = None):
    """Fly a map with a fixed time step and record its timeline."""
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("dt must be a positive, finite number of seconds")
    if max_steps < 1:
        raise ValueError("max_steps must be at least 1")
    if timeline_logger is not None and output_path is not None:
        raise ValueError("Supply either a timeline logger or an output path")
    logger = timeline_logger if timeline_logger is not None else TimelineLogger.for_map(map_ref.name, output_path)

    settings = SimulatorSettings.from_toml()
    lander_settings = LanderSettings.from_toml()
    physics_settings = LanderPhysicsSettings.from_toml()
    gravity = map_ref.getGravity()
    physics = LanderPhysics(physics_settings.vehicle_mass, V(0, 0), gravity, settings=physics_settings)
    lander = Lander(
        map_ref.getStartingX(), map_ref.getStartingY(), gravity.getY(),
        settings.initial_fuel, physics, collision_pixels=load_collision_pixels(lander_settings),
        settings=lander_settings,
    )
    engine = Engine(map_ref, lander, settings=settings, collision_detector=collision_detector)
    pilot = Pilot(map_ref, report, lander_settings=lander_settings, load_cached=load_cached)
    try:
        result = StepResult(engine.snapshot())
        logger.start(result.state)
        for step in range(1, max_steps + 1):
            action = pilot.control(result.state, dt)
            result = engine.step(action, dt)
            logger.record(action, result, step * dt)
            if result.events:
                return result.events[0]
        return "step_limit"
    finally:
        logger.close()
