"""Train and play RLlib DQN on the empty-map point-reaching task."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import gymnasium as gym
import numpy as np

from ..env import ANGLE_CONTROL_RATE, DiscreteFlightActions, RoboLanderPointEnv
from ..maps.model import Map
from ..utils.geometry import V


TRANSITION_COLUMNS = ("episode", "step", "state", "action", "reward", "next_state", "is_done")


class EmptyMapPointEnv(RoboLanderPointEnv):
    """Sample a goal near the spawn on a terrain-free map with normal gravity."""

    STEP_SECONDS = 0.1
    POSITION_SCALE = 12.0
    ARENA_LIMIT = 40.0

    def __init__(self, *, max_steps=200):
        super().__init__(Map(gravity=V(0, 10)), target=(0, 0), angle_control=ANGLE_CONTROL_RATE,
                         dt=self.STEP_SECONDS, max_steps=max_steps)

    def _reset_task(self):
        while True:
            x, y = self.np_random.uniform(-self.POSITION_SCALE, self.POSITION_SCALE, size=2)
            if x * x + y * y > 49:
                self.target = (float(x), float(y))
                return

    def _map_scale(self):
        return self.POSITION_SCALE

    def _goal_outcome(self, success):
        return (0.2 if self.hold_steps else 0.0), False

    def _evaluate_step(self, previous, result):
        reward, terminated, info = super()._evaluate_step(previous, result)
        if max(map(abs, result.state.position)) > self.ARENA_LIMIT:
            return reward - 100.0, True, {**info, "is_success": False, "out_of_bounds": True}
        return reward, terminated, info


class DQNPointEnv(gym.ActionWrapper):
    """Flatten the two integer controls to the single action index DQN requires."""

    def __init__(self, config=None):
        config = {} if config is None else config
        super().__init__(DiscreteFlightActions(EmptyMapPointEnv(max_steps=config.get("max_steps", 200))))
        self.action_space = gym.spaces.Discrete(121)
        episode_seed = config.get("episode_seed")
        self._episode_rng = np.random.default_rng(episode_seed) if episode_seed is not None else None

    def reset(self, *, seed=None, options=None):
        # RLlib can send the same reset seed for every complete-episode sample.
        if self._episode_rng is not None:
            seed = int(self._episode_rng.integers(2**32))
        return super().reset(seed=seed, options=options)

    def action(self, action):
        if not self.action_space.contains(action):
            raise ValueError("DQN action must be an integer in [0, 120]")
        throttle, rate = divmod(int(action), 11)
        return throttle, rate - 5


class DQNPlayer:
    """Run the saved policy greedily against a DQNPointEnv observation."""

    def __init__(self, checkpoint: Path):
        from ray.rllib.core.rl_module.rl_module import RLModule

        self.module = RLModule.from_checkpoint(checkpoint.resolve())
        self.module.eval()

    def action(self, observation) -> int:
        import torch
        from ray.rllib.core.columns import Columns

        with torch.inference_mode():
            batch = {Columns.OBS: torch.as_tensor(observation, dtype=torch.float32).unsqueeze(0)}
            result = self.module.forward_inference(batch)
            if Columns.ACTIONS in result:
                return int(result[Columns.ACTIONS].item())
            return int(result[Columns.ACTION_DIST_INPUTS].argmax(dim=-1).item())


class ExperienceLogger:
    """Buffer completed training episodes and write one transition CSV."""

    def __init__(self, path: Path):
        self.path = path
        self._rows = []

    def record_episode(self, episode):
        observations = [json.dumps(obs.tolist()) for obs in episode.get_observations()]
        actions_and_rewards = zip(episode.get_actions(), episode.get_rewards(), strict=True)
        final_step = len(episode) - 1
        for step, (action, reward) in enumerate(actions_and_rewards):
            self._rows.append((episode.id_, step, observations[step], int(action), float(reward),
                               observations[step + 1], int(step == final_step)))

    def flush(self):
        with self.path.open("x", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(TRANSITION_COLUMNS)
            writer.writerows(self._rows)
        self._rows.clear()


def train(output: Path, *, episodes=1000, max_steps=200, seed=42):
    """Collect one complete episode per iteration and train on replay minibatches."""
    import torch
    from ray.rllib.algorithms.dqn import DQNConfig

    print(f"GPU available: {torch.cuda.is_available()}")

    if episodes < 1 or max_steps < 1:
        raise ValueError("episodes and max_steps must be positive")
    output.mkdir(parents=True, exist_ok=False)
    logger = ExperienceLogger(output / "transitions.csv")

    def record_episode(*, episode, **kwargs):
        # Keep the logger shared with the local runner when RLlib copies its config.
        logger.record_episode(episode)

    torch.set_num_threads(1)
    batch_size = 128
    config = (
        DQNConfig()
        .environment(DQNPointEnv, env_config={"max_steps": max_steps, "episode_seed": seed},
                     disable_env_checking=True)
        .framework("torch")
        .rl_module(
            model_config={
                "fcnet_hiddens": [256, 256],
                "fcnet_activation": "tanh",
                "head_fcnet_hiddens": [],
                "head_fcnet_activation": "relu",
            }
        )
        .env_runners(num_env_runners=0, num_envs_per_env_runner=1,
                     rollout_fragment_length=1, batch_mode="complete_episodes")
        .learners(num_learners=0, num_gpus_per_learner=0)
        .training(train_batch_size_per_learner=batch_size, training_intensity=8 * batch_size,
                  num_steps_sampled_before_learning_starts=batch_size,
                  epsilon=[(0, 1.0), (max(1, episodes * max_steps // 2), 0.05)])
        .reporting(min_time_s_per_iteration=0, min_sample_timesteps_per_iteration=1,
                   min_train_timesteps_per_iteration=0)
        .callbacks(on_episode_end=record_episode)
        .debugging(seed=seed, log_level="ERROR")
    )
    algorithm = config.build_algo()
    try:
        for completed in range(1, episodes + 1):
            algorithm.train()
            if completed % 50 == 0 or completed == episodes:
                print(f"Completed {completed}/{episodes} episodes", flush=True)
        checkpoint = (output / "policy").resolve()
        algorithm.get_module().save_to_path(checkpoint)
        return checkpoint
    finally:
        try:
            logger.flush()
        finally:
            algorithm.stop()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    training = commands.add_parser("train")
    training.add_argument("output", type=Path, help="new output directory for the dataset and policy")
    training.add_argument("--episodes", type=int, default=1000)
    training.add_argument("--max-steps", type=int, default=200)
    training.add_argument("--seed", type=int, default=42)
    play = commands.add_parser("play")
    play.add_argument("checkpoint", type=Path)
    play.add_argument("--seed", type=int, default=43)
    play.add_argument("--episodes", type=int, default=1)
    play.add_argument("--max-steps", type=int, default=200)
    args = parser.parse_args(argv)
    if args.episodes < 1:
        parser.error("--episodes must be positive")
    if args.max_steps < 1:
        parser.error("--max-steps must be positive")
    if args.command == "train":
        print(f"Saved policy to {train(args.output, episodes=args.episodes, max_steps=args.max_steps, seed=args.seed)}")
        return

    player = DQNPlayer(args.checkpoint)
    env = DQNPointEnv({"max_steps": args.max_steps})
    successes = 0
    try:
        for episode in range(args.episodes):
            state, info = env.reset(seed=args.seed if episode == 0 else None)
            total_reward = 0.0
            for step in range(1, env.unwrapped.max_steps + 1):
                state, reward, terminated, truncated, info = env.step(player.action(state))
                total_reward += reward
                if terminated or truncated:
                    successes += int(info["is_success"])
                    print(f"Episode {episode + 1}, target {info['target']}, success {info['is_success']}, "
                          f"steps {step}, reward {total_reward:.2f}")
                    break
    finally:
        env.close()
    print(f"Reached and held {successes}/{args.episodes} targets")


if __name__ == "__main__":
    main()
