import math
import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

from robo_lander.core.collision import BoxCollisionDetector, CollisionDetector, CollisionResult
from robo_lander.core.engine import Engine, FlightAction, StepEvent
from robo_lander.core.landers import Lander
from robo_lander.maps.model import Map
from robo_lander.utils.geometry import Line, V
from robo_lander.core.physics import LanderPhysics
from robo_lander.settings import LanderSettings, SimulatorSettings
from robo_lander.simulation.simulator import TkSimulator


class SimulatorStepTests(unittest.TestCase):
    """Legacy flight behavior exercised through the extracted engine."""

    def make_engine(self, *, terrain=None, start_y=40, throttle=0, angle=-90, speed=0):
        if terrain is None:
            terrain = Line(V(20, 100), V(80, 100))
        gravity = V(0, 10)
        terrain_map = Map([terrain], gravity, 50, start_y)
        physics = LanderPhysics(1, V(speed, 0), gravity)

        # A one-pixel collision mask makes contact distances exact.
        lander_settings = replace(LanderSettings.from_toml(), lander_width=1, lander_height=1)
        lander = Lander(50, start_y, throttle, 100, physics,
                        collision_pixels=((0, 0),), settings=lander_settings)
        lander.resetControls(angle, throttle)
        return Engine(terrain_map, lander, settings=SimulatorSettings.from_toml(),
                      collision_detector=BoxCollisionDetector())

    def step_at(self, simulator, time_ms):
        with patch("robo_lander.simulation.simulator.time.monotonic_ns", return_value=time_ms * 1_000_000):
            return simulator.step()

    def test_step_applies_controls_before_physics_and_checks_contact_after_moving(self):
        engine = self.make_engine(throttle=2)
        lander = engine.lander
        trace = Mock()
        for owner, method in (
            (lander, "setThrottle"),
            (lander, "setTheta"),
            (lander, "step"),
            (lander.physics, "computeDisplacement"),
            (lander, "compute_world_collision_points"),
            (engine.collision_detector, "detect"),
        ):
            spy = Mock(wraps=getattr(owner, method))
            trace.attach_mock(spy, method)
            setattr(owner, method, spy)

        result = engine.step(FlightAction(100, -45), 0.2)
        state = result.state

        self.assertEqual(
            [call[0] for call in trace.mock_calls],
            ["setThrottle", "setTheta", "step", "computeDisplacement",
             "compute_world_collision_points", "detect"],
        )
        self.assertEqual((state.throttle, state.angle), (4, -81))
        expected_acceleration_x = 4 * math.cos(math.radians(-81))
        expected_acceleration_y = 10 + 4 * math.sin(math.radians(-81))
        self.assertAlmostEqual(state.acceleration[0], expected_acceleration_x)
        self.assertAlmostEqual(state.acceleration[1], expected_acceleration_y)
        self.assertAlmostEqual(state.velocity[0], expected_acceleration_x * 0.2)
        self.assertAlmostEqual(state.velocity[1], expected_acceleration_y * 0.2)
        self.assertAlmostEqual(state.position[0], 50 + expected_acceleration_x * 0.04)
        self.assertAlmostEqual(state.position[1], 40 + expected_acceleration_y * 0.04)
        self.assertAlmostEqual(state.fuel, 99.2)
        self.assertEqual(state.mass, 1)
        collision_point, = trace.detect.call_args.args[1]
        self.assertEqual((collision_point.getX(), collision_point.getY()), state.position)
        self.assertEqual(result.events, ())

    def test_earlier_state_keeps_its_values_after_advancing(self):
        engine = self.make_engine()
        action = FlightAction(0, -90)

        first = engine.step(action, 0.5).state
        second = engine.step(action, 0.5).state
        engine.lander.getPosition().setXY(0, 0)

        self.assertEqual(first.position, (50, 42.5))
        self.assertEqual(first.velocity, (0, 5))
        self.assertEqual(second.position, (50, 47.5))
        self.assertEqual(second.velocity, (0, 10))

    def test_flight_lands_and_pauses_at_contact(self):
        engine = self.make_engine(start_y=90)
        # Retain the desktop behavior test without starting its UI or planning thread.
        simulator = TkSimulator.__new__(TkSimulator)
        simulator.engine = engine
        simulator.lander = engine.lander
        simulator.settings = engine.settings
        simulator.timeline_logger = Mock()
        simulator.steps = 0
        simulator._closed = False
        simulator._recording_started = False
        simulator.simulation_time = 0
        simulator.player = Mock()
        simulator.player.control.return_value = FlightAction(0, -90)
        simulator.last_step_time = 0
        simulator.paused = False

        for time_ms in (250, 500, 750, 1000):
            self.assertEqual(self.step_at(simulator, time_ms).events, ())
            self.assertFalse(simulator.paused)
        landing = self.step_at(simulator, 1250)

        self.assertEqual(landing.events, (StepEvent.LANDED,))
        self.assertTrue(simulator.paused)
        self.assertEqual(simulator.lander.getPosition().getY(), 99.375)
        self.assertEqual(simulator.lander.getVelocity().getY(), 12.5)
        state, elapsed_time = simulator.player.control.call_args.args
        self.assertEqual(state.position, (50, 96.25))
        self.assertEqual(state.velocity, (0, 10))
        self.assertEqual(elapsed_time, 0.25)
        self.assertIsNone(self.step_at(simulator, 1500))
        self.assertEqual(simulator.lander.getPosition().getY(), 99.375)
        self.assertEqual(simulator.player.control.call_count, 5)
        self.assertEqual(simulator.timeline_logger.record.call_count, 5)
        action, result, elapsed_time = simulator.timeline_logger.record.call_args.args
        self.assertEqual(action, FlightAction(0, -90))
        self.assertEqual(result.events, (StepEvent.LANDED,))
        self.assertEqual(elapsed_time, 1.25)

    def test_landing_angle_and_speed_limits_are_strict(self):
        for angle, speed, landed in (
            (-93.99, 19.99, True),
            (-86.01, 19.99, True),
            (-94, 19.99, False),
            (-86, 19.99, False),
            (-90, 20, False),
        ):
            with self.subTest(angle=angle, speed=speed):
                engine = self.make_engine(start_y=99.5, angle=angle, speed=speed)
                result = engine.step(FlightAction(0, angle), 0)
                expected_event = StepEvent.LANDED if landed else StepEvent.CRASHED
                self.assertEqual(result.events, (expected_event,))

    def test_desktop_session_commands_work_without_tkinter(self):
        terrain = Map([Line(V(20, 100), V(80, 100))], V(0, 10), 50, 40)
        simulator = TkSimulator(terrain, run_ui=Mock(), timeline_logger=Mock())
        player = Mock()
        player.control.return_value = FlightAction(0, -90)

        self.assertFalse(simulator.resume())
        self.assertFalse(simulator.reset())
        simulator.prepare_flight(player)
        with patch("robo_lander.simulation.simulator.time.monotonic_ns", return_value=250_000_000):
            self.assertTrue(simulator.resume())
        self.assertIsNotNone(self.step_at(simulator, 500))
        self.assertTrue(simulator.pause())
        self.assertIsNone(self.step_at(simulator, 1500))
        self.assertEqual(simulator.simulation_time, 0.25)
        self.assertTrue(simulator.reset())
        self.assertEqual(simulator.engine.snapshot().position, (50, 40))
        self.assertEqual(simulator.engine.snapshot().fuel, simulator.settings.reset_fuel)
        self.assertIs(simulator.player, player)
        with patch("robo_lander.simulation.replay.build_replay_html"):
            simulator.close()

    def test_contact_with_sloped_terrain_crashes_at_safe_angle_and_speed(self):
        terrain = Line(V(20, 85), V(50, 100))
        engine = self.make_engine(terrain=terrain, start_y=100)
        result = engine.step(FlightAction(0, -90), 0)
        self.assertEqual(result.events, (StepEvent.CRASHED,))

    def test_one_pixel_clearance_is_not_contact(self):
        engine = self.make_engine(start_y=99)
        result = engine.step(FlightAction(0, -90), 0)
        self.assertEqual(result.events, ())

    def test_engine_uses_an_injected_detector(self):
        existing = self.make_engine()
        collision = CollisionResult(True, (V(20, 100), V(80, 100)), {})
        detector = Mock(spec=CollisionDetector)
        detector.detect.return_value = collision
        engine = Engine(existing.map, existing.lander, collision_detector=detector)

        result = engine.step(FlightAction(0, -90), 0)

        detector.detect.assert_called_once()
        self.assertEqual(result.events, (StepEvent.LANDED,))
        self.assertIs(engine.last_collision, collision)

    def test_collision_pixels_rotate_about_the_center_of_the_craft(self):
        settings = replace(LanderSettings.from_toml(), lander_width=3, lander_height=3)
        physics = LanderPhysics(1, V(0, 0), V(0, 10))
        lander = Lander(50, 40, 0, 100, physics,
                        collision_pixels=((0, 1), (1, 2)), settings=settings)
        # collision_pixels = ((0, 1), (1, 2)), settings = settings)

        lander.resetControls(-180, 0)
        first, second = lander.compute_world_collision_points()

        self.assertEqual((first.getX(), first.getY()), (50, 41))
        self.assertEqual((second.getX(), second.getY()), (51, 40))

    def test_lander_keeps_steering_command_between_steps(self):
        lander = self.make_engine().lander
        lander.setTheta(-70)
        self.assertEqual(lander.getTheta(), -90)
        lander.step(0.25)
        self.assertEqual(lander.getTheta(), -78.75)
        lander.step(0.25)
        self.assertEqual(lander.getTheta(), -70)

        lander.setThetaRate(-20)
        self.assertEqual(lander.getTheta(), -70)
        lander.step(0.25)
        lander.step(0.25)
        self.assertEqual(lander.getTheta(), -80)
        lander.setThetaRate(0)
        lander.step(0.25)
        self.assertEqual(lander.getTheta(), -80)

        lander.setTheta(-75)
        lander.step(0.25)
        self.assertEqual(lander.getTheta(), -75)


if __name__ == '__main__':
    unittest.main()
