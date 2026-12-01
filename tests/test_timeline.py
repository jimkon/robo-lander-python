import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robo_lander.core.engine import FlightAction, FlightState, StepEvent, StepResult
from robo_lander.simulation.timeline import TimelineLogger


class TimelineLoggerTests(unittest.TestCase):
    def test_json_lines_records_complete_initial_and_step_states(self):
        initial = FlightState((20, 30), (0, 0), (0, 0), 0, -90, 100, 1)
        first_step = FlightState((20, 31), (0, 4), (0, 16), 2, -89, 99.5, 1)
        action = FlightAction(5, -85)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "flight.jsonl"
            logger = TimelineLogger.for_map("maze", path)
            logger.start(initial)
            try:
                logger.record(action, StepResult(first_step), 0.25)
                logger.record(action, StepResult(first_step, (StepEvent.CRASHED,)), 0.5)
            finally:
                logger.close()

            start, first, last = [
                json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            ]
            self.assertEqual((start["step"], start["time"], start["action"], start["events"]),
                             (0, 0, None, []))
            self.assertEqual(start["state"]["position"], [20, 30])
            self.assertEqual(first, {
                "step": 1,
                "time": 0.25,
                "action": {"throttle": 5, "angle": -85},
                "state": {
                    "position": [20, 31],
                    "velocity": [0, 4],
                    "acceleration": [0, 16],
                    "throttle": 2,
                    "angle": -89,
                    "fuel": 99.5,
                    "mass": 1,
                },
                "events": [],
            })
            self.assertEqual((last["step"], last["time"], last["events"]), (2, 0.5, ["crashed"]))

    def test_default_replaces_previous_recording_with_a_json_array(self):
        state = FlightState((20, 30), (0, 0), (0, 0), 0, -90, 100, 1)
        action = FlightAction(5, -90)
        with tempfile.TemporaryDirectory() as directory, patch(
            "robo_lander.simulation.timeline.TIMELINE_DIR", Path(directory) / "timelines"
        ):
            logger = TimelineLogger.for_map("maze.json")
            self.assertEqual(logger.output_path, Path(directory) / "timelines" / "maze_temp.json")
            logger.output_path.parent.mkdir()
            logger.output_path.write_text("[]", encoding="utf-8")

            logger.start(state)
            logger.record(action, StepResult(state, (StepEvent.LANDED,)), 0.25)
            logger.close()
            logger.close()

            first, last = json.loads(logger.output_path.read_text(encoding="utf-8"))
            self.assertEqual((first["step"], first["time"], first["action"]), (0, 0, None))
            self.assertEqual((last["step"], last["time"]), (1, 0.25))
            self.assertEqual(last["action"], {"throttle": 5, "angle": -90})
            self.assertEqual(last["events"], ["landed"])

    def test_explicit_output_refuses_to_overwrite_an_existing_file(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "existing.jsonl"
            path.write_text("existing recording", encoding="utf-8")

            with self.assertRaises(FileExistsError):
                TimelineLogger.for_map("maze", path)

            self.assertEqual(path.read_text(encoding="utf-8"), "existing recording")

    def test_explicit_output_also_checks_for_existing_file_on_start(self):
        state = FlightState((20, 30), (0, 0), (0, 0), 0, -90, 100, 1)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "flight.jsonl"
            logger = TimelineLogger(path)
            path.write_text("another recording", encoding="utf-8")

            with self.assertRaises(FileExistsError):
                logger.start(state)
            logger.close()

            self.assertEqual(path.read_text(encoding="utf-8"), "another recording")

    def test_record_requires_an_open_recording_and_start_rejects_a_second_open(self):
        state = FlightState((20, 30), (0, 0), (0, 0), 0, -90, 100, 1)
        action = FlightAction(5, -90)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "flight.json"
            logger = TimelineLogger(path)
            with self.assertRaisesRegex(RuntimeError, "Start the timeline"):
                logger.record(action, StepResult(state), 0.25)
            logger.start(state)
            try:
                with self.assertRaisesRegex(RuntimeError, "already open"):
                    logger.start(state)
                logger.record(action, StepResult(state), 0.25)
            finally:
                logger.close()

            with self.assertRaisesRegex(RuntimeError, "Start the timeline"):
                logger.record(action, StepResult(state), 0.5)
            frames = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual([frame["step"] for frame in frames], [0, 1])

    def test_overlapping_default_recordings_publish_complete_files(self):
        first = FlightState((20, 30), (0, 0), (0, 0), 0, -90, 100, 1)
        second = FlightState((50, 60), (0, 0), (0, 0), 0, -90, 100, 1)
        with tempfile.TemporaryDirectory() as directory, patch(
            "robo_lander.simulation.timeline.TIMELINE_DIR", Path(directory)
        ):
            first_logger = TimelineLogger.for_map("maze")
            second_logger = TimelineLogger.for_map("maze")
            path = first_logger.output_path
            try:
                first_logger.start(first)
                second_logger.start(second)
                first_logger.close()
                first_recording = json.loads(path.read_text(encoding="utf-8"))
                self.assertEqual(first_recording[0]["state"]["position"], [20, 30])

                second_logger.record(FlightAction(1, -90), StepResult(second), 0.25)
                self.assertEqual(json.loads(path.read_text(encoding="utf-8")), first_recording)
                second_logger.close()
            finally:
                first_logger.close()
                second_logger.close()

            second_recording = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual([frame["step"] for frame in second_recording], [0, 1])
            self.assertEqual(second_recording[0]["state"]["position"], [50, 60])
            self.assertEqual(list(Path(directory).iterdir()), [path])
