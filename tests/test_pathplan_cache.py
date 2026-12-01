import json
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from robo_lander.maps.model import Map
from robo_lander.utils.geometry import Line, V
from robo_lander.solutions.player import PathPlanner, Pilot
from robo_lander.settings import LanderSettings
from robo_lander.simulation.simulator import HeadlessSimulator


class PathPlanCacheTests(unittest.TestCase):
    def test_cached_headless_flight_reuses_the_route_and_records_the_same_steps(self):
        terrain = Line(*(V(x, y) for x, y in (
            (300, 150), (400, 150), (405, 90), (350, 40), (295, 90), (300, 150),
        )))
        terrain_map = Map([terrain], V(0, 10), 350, 130, name="maze.json")
        reports = []
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            options = {"dt": 0.01, "max_steps": 500, "report": reports.append}
            with patch("robo_lander.solutions.player.PATH_PLAN_CACHE_DIR", root / "pathplans"), \
                    patch.object(Pilot, "MAX_SAFETY_GAP", 0):
                with patch.object(PathPlanner, "load", side_effect=AssertionError("cache read disabled")):
                    first_outcome = HeadlessSimulator(
                        terrain_map, output_path=root / "first.jsonl", load_cached=False, **options,
                    ).run()
                cache = root / "pathplans" / "maze.json"
                serialized_plan = json.loads(cache.read_text(encoding="utf-8"))
                self.assertEqual(serialized_plan["pathPoints"][0], [350, 130])
                self.assertEqual(serialized_plan["safety_gap"], 0)

                with patch.object(PathPlanner, "initMap", side_effect=AssertionError("built a cached grid")):
                    simulator = HeadlessSimulator(terrain_map, output_path=root / "second.jsonl", **options)
                    first_step = simulator.step()
                    self.assertEqual(simulator.steps, 1)
                    self.assertEqual(simulator.simulation_time, options["dt"])
                    self.assertEqual(first_step.events, ())
                    second_outcome = simulator.run()
                self.assertTrue(any("Path planner: loaded" in message for message in reports))
                self.assertEqual(first_outcome, "landed")
                self.assertEqual(second_outcome, first_outcome)
                first = (root / "first.jsonl").read_bytes()
                self.assertEqual(first, (root / "second.jsonl").read_bytes())
                initial, *steps = [json.loads(line) for line in first.splitlines()]
                self.assertEqual((initial["step"], initial["time"], initial["action"]), (0, 0, None))
                self.assertEqual(steps[-1]["events"], ["landed"])
                self.assertEqual(steps[-1]["time"], steps[-1]["step"] * options["dt"])

                settings = replace(LanderSettings.from_toml(), lander_width=23)
                self.assertFalse(PathPlanner(terrain_map, lander_settings=settings).load("maze", max_safety_gap=0))
                terrain_map.setStartingX(351)
                self.assertFalse(PathPlanner(terrain_map).load("maze", max_safety_gap=0))
                cache.write_text("{", encoding="utf-8")
                self.assertFalse(PathPlanner(terrain_map).load("maze", max_safety_gap=0))
