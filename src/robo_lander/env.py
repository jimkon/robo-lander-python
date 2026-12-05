"""Gymnasium interface for training agents to land a Robo Lander craft."""

from __future__ import annotations

from pathlib import Path

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from .core.engine import Engine, FlightAction, StepEvent
from .core.landers import Lander
from .core.physics import LanderPhysics
from .maps.model import Map
from .settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings
from .utils.geometry import V
from .utils.sprites import load_collision_pixels

ANGLE_CONTROL_TARGET = "target"
ANGLE_CONTROL_RATE = "rate"


class RoboLanderEnv(gym.Env):
    """Fixed-step lander environment.

    Actions are normalized ``[throttle, angle]`` values in ``[-1, 1]``. The
    angle action is a target angle or a turn-rate command, depending on mode.
    Observations are normalized position, velocity, angle, throttle and fuel.
    """

    metadata = {"render_modes": []}

    def __init__(self, map_ref: Map | str | Path = "maze2", *, dt: float = 0.01,
                 max_steps: int = 10_000, settings: SimulatorSettings | None = None,
                 lander_settings: LanderSettings | None = None,
                 physics_settings: LanderPhysicsSettings | None = None,
                 angle_control: str = ANGLE_CONTROL_TARGET):
        super().__init__()
        if dt <= 0 or not np.isfinite(dt):
            raise ValueError("dt must be a positive, finite number")
        if max_steps < 1:
            raise ValueError("max_steps must be at least 1")
        if angle_control not in (ANGLE_CONTROL_TARGET, ANGLE_CONTROL_RATE):
            raise ValueError("angle_control must be 'target' or 'rate'")
        self.map = map_ref if isinstance(map_ref, Map) else Map.load(map_ref)
        self.dt, self.max_steps = float(dt), int(max_steps)
        self.settings = settings or SimulatorSettings.from_toml()
        self.lander_settings = lander_settings or LanderSettings.from_toml()
        self.physics_settings = physics_settings or LanderPhysicsSettings.from_toml()
        self.angle_control = angle_control
        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(8,), dtype=np.float32)
        self.steps = 0
        self.engine: Engine
        self._make_engine()

    def _make_engine(self):
        gravity = self.map.getGravity()
        physics = LanderPhysics(self.physics_settings.vehicle_mass, V(0, 0), gravity,
                                settings=self.physics_settings)
        lander = Lander(self.map.getStartingX(), self.map.getStartingY(), gravity.getY(),
                        self.settings.initial_fuel, physics,
                        collision_pixels=load_collision_pixels(self.lander_settings),
                        settings=self.lander_settings)
        self.engine = Engine(self.map, lander, settings=self.settings)

    def _observation(self):
        state = self.engine.snapshot()
        pad = self.map.getLandingBase()
        scale = float(max(1, self.map.maxx, self.map.maxy, self.map.getWidth(), self.map.getHeight()))
        pad_x = (pad.getPoints()[0].getX() + pad.getPoints()[-1].getX()) / 2 if pad else self.map.getStartingX()
        pad_y = pad.getPoints()[0].getY() if pad else self.map.getStartingY()
        angle_range = max(1.0, self.lander_settings.max_abs_angle)
        fuel_scale = max(1.0, self.settings.initial_fuel)
        return np.asarray([
            (state.position[0] - pad_x) / scale, (state.position[1] - pad_y) / scale,
            state.velocity[0] / scale, state.velocity[1] / scale,
            (state.angle - self.lander_settings.upright_angle) / angle_range,
            state.throttle / max(1.0, self.lander_settings.max_throttle),
            state.fuel / fuel_scale, (pad_y - state.position[1]) / scale,
        ], dtype=np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.steps = 0
        self._make_engine()
        return self._observation(), {"state": self.engine.snapshot()}

    def step(self, action):
        action = np.asarray(action, dtype=np.float32)
        if not self.action_space.contains(action):
            raise ValueError(f"action must be a length-2 vector in [-1, 1], got {action}")
        throttle = (float(action[0]) + 1) * 0.5 * self.lander_settings.max_throttle
        if self.angle_control == ANGLE_CONTROL_TARGET:
            angle = self.lander_settings.upright_angle + float(action[1]) * self.lander_settings.max_abs_angle
            self.engine.lander.setTheta(angle, self.lander_settings.apply_immediately)
        else:
            lander = self.engine.lander
            angle = lander.getTheta() + float(action[1]) * self.lander_settings.max_angle_change_rate * self.dt
            angle = min(self.lander_settings.upright_angle + self.lander_settings.max_abs_angle,
                        max(self.lander_settings.upright_angle - self.lander_settings.max_abs_angle, angle))
        result = self.engine.step(FlightAction(throttle, angle), self.dt)
        self.steps += 1
        landed = StepEvent.LANDED in result.events
        crashed = StepEvent.CRASHED in result.events
        terminated = landed or crashed
        truncated = self.steps >= self.max_steps and not terminated
        reward = 100.0 if landed else (-100.0 if crashed else -0.01)
        return self._observation(), reward, terminated, truncated, {
            "event": result.events[0].value if result.events else None,
            "state": result.state,
        }
