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

### Discrete actions

Wrap either task in `DiscreteFlightActions` with `angle_control="rate"`.

```python
from robo_lander.env import DiscreteFlightActions, RoboLanderEnv

env = DiscreteFlightActions(RoboLanderEnv("maze2", angle_control="rate"))
observation, info = env.reset(seed=42)
observation, reward, terminated, truncated, info = env.step([5, 0])
```

The action space is a `MultiDiscrete` vector `[throttle, rate]` with 121 possible pairs. Throttle `0` requests zero thrust and `10` requests full thrust. Rate `-5` and `5` request the maximum turn rate in opposite directions, and `0` holds the current angle. Intermediate levels scale linearly. The wrapper uses the underlying task's observations and rewards.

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

### Run a point-reaching episode

From the project root, run `uv sync`, save the example as `run_point.py`, and run `uv run python run_point.py`. The environment runs headlessly.

```python
from robo_lander.env import RoboLanderPointEnv

env = RoboLanderPointEnv("maze2", target=(30, 50), angle_control="rate")
obs, info = env.reset(seed=42)

try:
    while True:
        state = info["state"]
        y = state.position[1]
        vy = state.velocity[1]

        # This target is directly below the spawn, so only throttle is needed.
        thrust = min(20, max(0, 10 + 0.6 * (y - 50) + 1.8 * vy))
        obs, reward, terminated, truncated, info = env.step([thrust / 10 - 1, 0])

        if terminated or truncated:
            elapsed = env.steps * env.dt
            print(f"Success = {info['is_success']} after {elapsed:.2f} simulated seconds")
            break
finally:
    env.close()
```

With the default settings, this controller reaches and holds the target in 7.19 simulated seconds.

To train a policy with integer actions, wrap the point-reaching environment before calling `reset`. The policy should return `[throttle_level, turn_rate_level]` with ranges `0–10` and `−5–5`.

```python
from robo_lander.env import DiscreteFlightActions, RoboLanderPointEnv

env = DiscreteFlightActions(
    RoboLanderPointEnv("maze2", target=(30, 50), angle_control="rate")
)
obs, info = env.reset(seed=42)
```

## Define another task

Subclass `BaseRoboLanderEnv` and implement `_make_observation_space()` and `_observation(state)` for the observation format. Override `_make_action_space()` and `_decode_action(action)` together to use different controls. The decoder returns a `FlightAction` or `TurnRateAction` for the shared engine. Implement `_evaluate_step(previous, result)` to return the reward, termination flag, and task-specific info. It receives the flight states before and after the step and any contact event. The base class creates and resets the engine, advances it once per action, and applies the episode time limit.

## Train and play an RLlib DQN policy

### Training dashboard

Run `uv run --group rl --group dashboard python scripts/RL/training_dashboard.py` from the project root. Choose a run from `tmp/RL/train`. The Overview tab plots total reward and length by episode. The reward plot marks episodes that finished with a completed hold, inferred from the final observation. The Episode replay tab reconstructs the recorded trajectory and target from `transitions.csv` and displays the existing replay player in the browser. Replay HTML is generated in memory.

Run the default experiment from the project root with `uv run --group rl python scripts/RL/train_dqn.py`. The launcher saves the policy and dataset to a fresh `tmp/dqn-point-*` directory.

To debug from PyCharm, select `train` or `play` in `COMMAND` at the top of `scripts/RL/train_dqn.py`, edit `TRAIN_ARGS` or `PLAY_ARGS`, and debug the file with no script parameters. For `play`, set the path in `PLAY_ARGS` to your saved `policy/` directory. Use the project interpreter with the `rl` dependencies installed.

```shell
uv sync --group rl
uv run --group rl python scripts/RL/train_dqn.py train tmp/dqn-point
uv run --group rl python scripts/RL/train_dqn.py play tmp/dqn-point/policy --episodes 10 --seed 43
```

The launcher forwards explicit arguments to [`robo_lander.solutions.dqn.main()`](src/robo_lander/solutions/dqn.py), the same entry point used by `python -m robo_lander.solutions.dqn`. `uv run --group rl` runs the command with the project's RL dependencies, including Ray RLlib and PyTorch. Use `--help`, `train --help`, or `play --help` after the script name to see the available arguments.

| Argument | `train` | `play` |
| --- | --- | --- |
| What it runs | Collects experience, trains the policy, and saves the dataset and checkpoint | Loads the checkpoint into `DQNPlayer` and evaluates greedy actions on newly sampled targets |
| Required path | `output`, a new directory for the training outputs | `checkpoint`, the saved `policy/` directory |
| `--episodes` | Completed training episodes (default `1000`) | Evaluation episodes (default `1`) |
| `--max-steps` | Maximum actions per episode (default `200`) | Maximum actions per episode (default `200`) |
| `--seed` | Training seed (default `42`) | Seed for the evaluation target sequence (default `43`) |
| `-h`, `--help` | Prints training arguments | Prints evaluation arguments |

For example, `play tmp/dqn-point/policy --episodes 10 --seed 43` evaluates the policy saved under `tmp/dqn-point/policy` for ten episodes with the same reproducible target sequence each time. It prints each episode's result and the total number of targets reached and held.

Training defaults to 1,000 episodes with one local environment and a CPU PyTorch learner. Each episode starts at the origin on a terrain-free map under normal gravity. The target is sampled from a square extending 12 map units on each axis, excluding points within 7 units of spawn. The time step is 0.1 seconds, with a 200-step limit. Flying outside `[-40, 40]` on either axis ends the episode with a penalty. Use `--episodes`, `--max-steps`, and `--seed` to change the training budget or random seed. RLlib collects episodes online and trains from minibatches sampled from replay after a short warmup.

DQN uses a single `Discrete(121)` action index. The index is `11 * throttle_level + turn_rate_level + 5`, so the policy still has access to every pair from `DiscreteFlightActions`. The `play` command loads the saved policy and reports results on new targets without exploration.

The DQN task rewards each step of hovering within 5 map units of the target at a speed of 1 map unit per second or less with a `+0.2` bonus. This is added to the distance-progress reward and the `−0.1` time cost. Holding for one second sets `is_success` while the hold continues. The episode keeps running until the step limit or an out-of-bounds failure.

The output directory must be new. It receives a `policy/` checkpoint and a `transitions.csv` dataset with `episode`, `step`, `state`, `action`, `reward`, `next_state`, and `is_done` columns. `episode` identifies an episode, `step` starts at zero, and the two state columns store JSON arrays of observations. `action` is the DQN index. `is_done` is `1` on the final row of each episode, including time-limit truncations, and `0` elsewhere. The logger keeps completed episodes in memory during training and writes the CSV once at shutdown. Each transition appears once, even when replay samples it repeatedly.
