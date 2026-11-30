import json
import math
from dataclasses import asdict

from .collision import CollisionDetector
from .engine import Engine, FlightAction, StepResult
from .landers import Lander
from .misc import V
from .physics import LanderPhysics
from .player import Pilot
from .settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings
from .sprites import load_collision_pixels


DEFAULT_STEP_SECONDS = 0.01
DEFAULT_MAX_STEPS = 30_000


def run_headless(map_ref, output_path, *, dt, max_steps, load_cached=True, report=print,
                 collision_detector: CollisionDetector | None = None):
    """Fly a map with a fixed time step and write one JSON record per step."""
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("dt must be a positive, finite number of seconds")
    if max_steps < 1:
        raise ValueError("max_steps must be at least 1")
    if output_path.exists():
        raise FileExistsError(f"Timeline already exists: {output_path}")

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
    pilot = Pilot(lander, map_ref, report, load_cached=load_cached)
    with output_path.open("x", encoding="utf-8") as timeline:
        write_frame(timeline, 0, 0, None, StepResult(engine.snapshot()))
        for step in range(1, max_steps + 1):
            pilot.control(dt)
            action = FlightAction(pilot.getThrottle(), pilot.getTheta())
            result = engine.step(action, dt)
            write_frame(timeline, step, step * dt, action, result)
            if result.events:
                return result.events[0]
    return "step_limit"


def write_frame(timeline, step, simulation_time, action, result):
    record = {
        "step": step,
        "time": simulation_time,
        "action": asdict(action) if action is not None else None,
        "state": asdict(result.state),
        "events": result.events,
    }
    timeline.write(json.dumps(record, allow_nan=False) + "\n")
