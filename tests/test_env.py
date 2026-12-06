import unittest

from robo_lander.env import DiscreteFlightActions, RoboLanderEnv, RoboLanderPointEnv
from robo_lander.utils.geometry import V


class DiscreteFlightActionTests(unittest.TestCase):
    def test_discrete_actions_match_continuous_rate_actions(self):
        for task, options in ((RoboLanderEnv, {}), (RoboLanderPointEnv, {"target": (30, 50)})):
            with self.subTest(task=task.__name__):
                continuous = task(angle_control="rate", **options)
                discrete = DiscreteFlightActions(task(angle_control="rate", **options))
                self.addCleanup(continuous.close)
                self.addCleanup(discrete.close)
                continuous.reset()
                discrete.reset()
                for levels, action in (([0, -5], [-1, -1]), ([10, 5], [1, 1]), ([5, 0], [0, 0])):
                    self.assertTrue(discrete.action_space.contains(levels))
                    actual = discrete.step(levels)
                    expected = continuous.step(action)
                    self.assertEqual(tuple(actual[0]), tuple(expected[0]))
                    self.assertEqual(actual[1:], expected[1:])

    def test_rejects_fractional_and_out_of_range_actions(self):
        env = DiscreteFlightActions(RoboLanderEnv(angle_control="rate"))
        self.addCleanup(env.close)
        for action in ([0, -6], [11, 0], [3.5, 0], [0, 0, 0]):
            with self.subTest(action=action), self.assertRaises(ValueError):
                env.step(action)


class PointEnvTests(unittest.TestCase):
    def make_env(self, **kwargs):
        env = RoboLanderPointEnv("maze2", target=(30, 30), hold_duration=0.02, **kwargs)
        self.addCleanup(env.close)
        return env

    def test_hold_requires_consecutive_slow_steps_and_resets_between_episodes(self):
        env = self.make_env()
        observation, info = env.reset(seed=42)
        self.assertTrue(env.observation_space.contains(observation))
        self.assertEqual(tuple(observation[:2]), (0, 0))
        self.assertEqual(info["target"], (30, 30))

        observation, _, terminated, _, _ = env.step([0, 0])
        self.assertFalse(terminated)
        self.assertEqual(observation[-1], 0.5)

        env.engine.lander.physics.setVelocity(V(2, 0))
        observation, _, terminated, _, info = env.step([0, 0])
        self.assertFalse(terminated)
        self.assertLess(info["distance"], env.position_tolerance)
        self.assertEqual(observation[-1], 0)

        env.engine.lander.physics.setVelocity(V(0, 0))
        env.step([0, 0])
        observation, reward, terminated, truncated, info = env.step([0, 0])
        self.assertTrue(terminated)
        self.assertFalse(truncated)
        self.assertTrue(info["is_success"])
        self.assertEqual(observation[-1], 1)
        self.assertAlmostEqual(reward, 99.99)

        observation, info = env.reset()
        self.assertEqual(observation[-1], 0)
        self.assertFalse(info["is_success"])

    def test_time_limit_truncates_an_incomplete_hold(self):
        env = self.make_env(max_steps=1)
        env.reset()
        _, _, terminated, truncated, info = env.step([0, 0])
        self.assertFalse(terminated)
        self.assertTrue(truncated)
        self.assertFalse(info["is_success"])
