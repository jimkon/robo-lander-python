"""Gymnasium tasks backed by the Robo Lander simulation engine."""

from __future__ import annotations

from abc import ABC, abstractmethod
from math import ceil, dist, hypot
from pathlib import Path

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from .core.engine import Engine, FlightAction, FlightState, StepEvent, StepResult, TurnRateAction
from .core.landers import Lander
from .core.physics import LanderPhysics
from .maps.model import Map
from .settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings
from .utils.geometry import V
from .utils.sprites import load_collision_pixels

ANGLE_CONTROL_TARGET = "target"
ANGLE_CONTROL_RATE = "rate"


class DiscreteFlightActions(gym.ActionWrapper):
    """Use integer throttle levels 0–10 and turn-rate levels −5–5."""

    def __init__(self, env: BaseRoboLanderEnv):
        if env.angle_control != ANGLE_CONTROL_RATE:
            raise ValueError("DiscreteFlightActions requires angle_control='rate'")
        super().__init__(env)
        self.action_space = spaces.MultiDiscrete([11, 11], start=[0, -5])

    def action(self, action):
        levels = np.asarray(action)
        if not np.issubdtype(levels.dtype, np.integer) or not self.action_space.contains(levels):
            raise ValueError("action must be two integers: throttle in [0, 10] and rate in [-5, 5]")
        throttle, rate = levels
        return np.asarray([throttle / 5 - 1, rate / 5], dtype=np.float32)


class BaseRoboLanderEnv(gym.Env, ABC):
    """Share engine setup, fixed-step execution, and time limits across tasks."""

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
        self.action_space = self._make_action_space()
        self.observation_space = self._make_observation_space()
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

    def _map_scale(self):
        return float(max(1, self.map.maxx, self.map.maxy, self.map.getWidth(), self.map.getHeight()))

    def _normalized_flight_state(self, state: FlightState, reference: tuple[float, float], scale: float):
        angle_range = max(1.0, self.lander_settings.max_abs_angle)
        fuel_scale = max(1.0, self.settings.initial_fuel)
        return (
            (state.position[0] - reference[0]) / scale, (state.position[1] - reference[1]) / scale,
            state.velocity[0] / scale, state.velocity[1] / scale,
            (state.angle - self.lander_settings.upright_angle) / angle_range,
            state.throttle / max(1.0, self.lander_settings.max_throttle),
            state.fuel / fuel_scale,
        )

    def _make_action_space(self) -> spaces.Space:
        return spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)

    def _decode_action(self, action) -> FlightAction | TurnRateAction:
        action = np.asarray(action, dtype=np.float32)
        if not self.action_space.contains(action):
            raise ValueError(f"action must be a length-2 vector in [-1, 1], got {action}")
        throttle = (float(action[0]) + 1) * 0.5 * self.lander_settings.max_throttle
        if self.angle_control == ANGLE_CONTROL_TARGET:
            angle = self.lander_settings.upright_angle + float(action[1]) * self.lander_settings.max_abs_angle
            return FlightAction(throttle, angle)
        rate = float(action[1]) * self.lander_settings.max_angle_change_rate
        return TurnRateAction(throttle, rate)

    @abstractmethod
    def _make_observation_space(self) -> spaces.Space:
        """Declare the space returned by _observation."""

    @abstractmethod
    def _observation(self, state: FlightState):
        """Encode the current flight and task state."""

    @abstractmethod
    def _evaluate_step(self, previous: FlightState, result: StepResult) -> tuple[float, bool, dict]:
        """Return the reward, termination flag, and task info for one step."""

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.steps = 0
        self._reset_task()
        self._make_engine()
        state = self.engine.snapshot()
        return self._observation(state), {"state": state}

    def _reset_task(self):
        """Initialize episode-specific task state after seeding the RNG."""

    def step(self, action):
        command = self._decode_action(action)
        previous = self.engine.snapshot()
        result = self.engine.step(command, self.dt)
        self.steps += 1
        reward, terminated, task_info = self._evaluate_step(previous, result)
        truncated = self.steps >= self.max_steps and not terminated
        return self._observation(result.state), reward, terminated, truncated, {
            **task_info,
            "event": result.events[0].value if result.events else None,
            "state": result.state,
        }


class RoboLanderEnv(BaseRoboLanderEnv):
    """Fly to the landing pad and touch down safely."""

    def _make_observation_space(self):
        return spaces.Box(-np.inf, np.inf, shape=(8,), dtype=np.float32)

    def _observation(self, state):
        pad = self.map.getLandingBase()
        if pad:
            points = pad.getPoints()
            reference = ((points[0].getX() + points[-1].getX()) / 2, points[0].getY())
        else:
            reference = (self.map.getStartingX(), self.map.getStartingY())
        scale = self._map_scale()
        flight = self._normalized_flight_state(state, reference, scale)
        return np.asarray((*flight, (reference[1] - state.position[1]) / scale), dtype=np.float32)

    def _evaluate_step(self, previous, result):
        landed = StepEvent.LANDED in result.events
        crashed = StepEvent.CRASHED in result.events
        reward = 100.0 if landed else (-100.0 if crashed else -0.01)
        return reward, landed or crashed, {}


class RoboLanderPointEnv(BaseRoboLanderEnv):
    """Reach an airborne point and stay near it at low speed."""

    def __init__(self, map_ref: Map | str | Path = "maze2", *, target: tuple[float, float],
                 position_tolerance: float = 5.0, speed_tolerance: float = 1.0,
                 hold_duration: float = 1.0, **kwargs):
        target = np.asarray(target, dtype=float)
        if target.shape != (2,) or not np.isfinite(target).all():
            raise ValueError("target must contain two finite coordinates")
        for name, value in (("position_tolerance", position_tolerance),
                            ("speed_tolerance", speed_tolerance), ("hold_duration", hold_duration)):
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive and finite")
        self.target = (float(target[0]), float(target[1]))
        self.position_tolerance = position_tolerance
        self.speed_tolerance = speed_tolerance
        self.hold_steps = 0
        super().__init__(map_ref, **kwargs)
        self.required_hold_steps = ceil(hold_duration / self.dt)

    def _make_observation_space(self):
        return spaces.Box(
            low=np.array([-np.inf] * 9 + [0.0], dtype=np.float32),
            high=np.array([np.inf] * 9 + [1.0], dtype=np.float32),
        )

    def _observation(self, state):
        scale = self._map_scale()
        flight = self._normalized_flight_state(state, self.target, scale)
        progress = min(1.0, self.hold_steps / self.required_hold_steps)
        return np.asarray((*flight, self.target[0] / scale, self.target[1] / scale, progress),
                          dtype=np.float32)

    def reset(self, *, seed=None, options=None):
        self.hold_steps = 0
        observation, info = super().reset(seed=seed, options=options)
        info.update(self._point_info(info["state"], False))
        return observation, info

    def _point_info(self, state, success):
        return {"target": self.target, "distance": dist(state.position, self.target),
                "speed": hypot(*state.velocity), "hold_steps": self.hold_steps, "is_success": success}

    def _goal_outcome(self, success):
        """Return the goal bonus and whether the goal ends the episode."""
        return (100.0, True) if success else (0.0, False)

    def _evaluate_step(self, previous, result):
        state = result.state
        distance = dist(state.position, self.target)
        contact = bool(result.events)
        if not contact and distance <= self.position_tolerance and hypot(*state.velocity) <= self.speed_tolerance:
            self.hold_steps += 1
        else:
            self.hold_steps = 0
        success = self.hold_steps >= self.required_hold_steps
        reward = (dist(previous.position, self.target) - distance) / self._map_scale() - self.dt
        bonus, goal_terminated = self._goal_outcome(success)
        return reward + bonus - (100.0 if contact else 0.0), contact or goal_terminated, self._point_info(state, success)
