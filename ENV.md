# Robo Lander Gymnasium environment

`robo_lander.env.RoboLanderEnv` exposes the existing lander physics as a fixed-step Gymnasium environment for reinforcement-learning experiments. Gymnasium is included as a project dependency. With `uv`, sync the environment before use:

```shell
uv sync
```

## Basic use

```python
from robo_lander.env import RoboLanderEnv

env = RoboLanderEnv("maze2")  # map name, map path, or a robo_lander.maps.model.Map
observation, info = env.reset(seed=42)

while True:
    action = env.action_space.sample()  # replace with the agent's policy
    observation, reward, terminated, truncated, info = env.step(action)
    if terminated or truncated:
        break

env.close()
```

## Actions

Actions are a `float32` vector of shape `(2,)`, with both values in `[-1, 1]`:

| Index | Meaning | Mapping |
| --- | --- | --- |
| `action[0]` | Throttle | `-1` is zero thrust; `1` is maximum throttle |
| `action[1]` | Angle control | Meaning depends on `angle_control`, described below |

Choose one angle-control mode when constructing the environment:

```python
target_env = RoboLanderEnv("maze2", angle_control="target")
rate_env = RoboLanderEnv("maze2", angle_control="rate")
```

- `angle_control="target"` (default): `action[1]` selects a target angle across the configured angle range. The lander turns toward it at the configured maximum angle-change rate. It does not change angle instantly.
- `angle_control="rate"`: `action[1]` directly selects turn direction and speed. `-1` turns at the maximum configured rate in one direction, `1` at the maximum rate in the other direction, and `0` holds the current angle. There is no target angle; angle changes by `action[1] * max_angle_change_rate * dt` per step and is clamped to the configured range.

The throttle action behaves the same in either mode. It requests a throttle from zero to maximum, subject to the lander's configured throttle adjustment rate.

## Observation

The observation is a `float32` vector of shape `(8,)`. Values are normalized using map dimensions, the angle range, and initial fuel. The entries are:

| Index | Meaning |
| --- | --- |
| `0` | Horizontal position relative to the landing pad center |
| `1` | Vertical position relative to landing pad height |
| `2` | Horizontal velocity |
| `3` | Vertical velocity |
| `4` | Angle offset from upright |
| `5` | Current throttle |
| `6` | Remaining fuel |
| `7` | Height above the landing pad |

The environment uses the first horizontal map segment as the landing pad, matching the simulator's map convention. If a map has no horizontal segment, the start position is used as the observation reference.

## Rewards and episode endings

- Each ordinary step gives `-0.01`.
- Landing gives `+100` and sets `terminated=True`.
- Crashing gives `-100` and sets `terminated=True`.
- Reaching `max_steps` without landing or crashing sets `truncated=True`.

`terminated` indicates a task event; `truncated` indicates the time limit ended the episode. An episode ends when either is true.

## Configuration

```python
env = RoboLanderEnv("maze2", dt=0.01, max_steps=10_000, angle_control="rate")
```

`dt` is the simulated duration of each action in seconds. `max_steps` is the episode step limit. The environment also accepts optional `settings`, `lander_settings`, and `physics_settings` objects from `robo_lander.settings` for custom experiments. Calling `reset(seed=...)` resets the physics state and seeds Gymnasium's random generator; the current map and initial state are deterministic.

## Reach and hold a point

```python
from robo_lander.env import RoboLanderPointEnv

env = RoboLanderPointEnv(
    "maze2", target=(30, 50), angle_control="rate",
    position_tolerance=5.0, speed_tolerance=1.0, hold_duration=1.0,
)
observation, info = env.reset(seed=42)
```

Choose an unobstructed `target` in map coordinates, with x increasing rightward and y increasing downward. Both steering modes use the same actions as `RoboLanderEnv`. The point observation is a ten-value `float32` vector. Its first two values are the lander's position relative to the target. The next five are velocity x and y, angle offset, throttle, and fuel. The last three are the normalized target x and y and the fraction of the required hold completed. Positions and velocities use the map scale described above. `info` includes the target, distance and speed in map units and map units per second, consecutive qualifying steps, and `is_success`.

Each step rewards the reduction in distance to the target divided by the map scale and subtracts `dt` to favor shorter flights. Success adds `100` and ends the episode after the lander stays within both tolerances for `ceil(hold_duration / dt)` consecutive steps. Leaving either tolerance resets the hold. Any terrain contact ends the episode with a `100` penalty, including a safe landing. `max_steps` still sets the time limit.

## Define another task

Subclass `BaseRoboLanderEnv` and implement `_make_observation_space()` and `_observation(state)` for the observation format. Override `_make_action_space()` and `_decode_action(action)` together to use different controls. The decoder returns a `FlightAction` or `TurnRateAction` for the shared engine. Implement `_evaluate_step(previous, result)` to return the reward, termination flag, and task-specific info. It receives the flight states before and after the step and any contact event. The base class creates and resets the engine, advances it once per action, and applies the episode time limit.
