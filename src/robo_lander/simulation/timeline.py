import json
import tempfile
from dataclasses import asdict
from pathlib import Path

from ..core.engine import StepResult
from ..utils.paths import PROJECT_DIR


TIMELINE_DIR = PROJECT_DIR / "tmp" / "timelines"


class TimelineLogger:
    """Own a recording's output file and its step numbering."""

    def __init__(self, output_path, *, replace_existing=False):
        self.output_path = Path(output_path)
        self.replace_existing = replace_existing
        self.json_lines = self.output_path.suffix.lower() == ".jsonl"
        self._stream = None
        self._temporary_path = None
        self._step = 0
        if not replace_existing and self.output_path.exists():
            raise FileExistsError(f"Timeline already exists: {self.output_path}")

    @classmethod
    def for_map(cls, map_name, output_path=None):
        if output_path is not None:
            return cls(output_path)
        return cls(TIMELINE_DIR / f"{Path(map_name or 'map').stem}_temp.json",
                   replace_existing=True)

    def start(self, state):
        if self._stream is not None:
            raise RuntimeError("Timeline recording is already open")
        if self.replace_existing:
            self.output_path.parent.mkdir(parents=True, exist_ok=True)
            self._stream = tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", dir=self.output_path.parent, delete=False,
            )
            self._temporary_path = Path(self._stream.name)
        else:
            self._stream = self.output_path.open("x", encoding="utf-8")
        self._step = 0
        if not self.json_lines:
            self._stream.write("[\n")
        self._write(0, None, StepResult(state))

    def record(self, action, result, simulation_time):
        if self._stream is None:
            raise RuntimeError("Start the timeline before recording a step")
        self._step += 1
        self._write(simulation_time, action, result)

    def _write(self, simulation_time, action, result):
        record = {
            "step": self._step,
            "time": simulation_time,
            "action": asdict(action) if action is not None else None,
            "state": asdict(result.state),
            "events": result.events,
        }
        encoded = json.dumps(record, allow_nan=False)
        if self.json_lines:
            self._stream.write(encoded + "\n")
        else:
            if self._step:
                self._stream.write(",\n")
            self._stream.write(encoded)

    def close(self):
        if self._stream is None:
            return
        try:
            with self._stream as stream:
                if not self.json_lines:
                    stream.write("\n]\n")
            if self._temporary_path is not None:
                self._temporary_path.replace(self.output_path)
        finally:
            self._stream = None
            if self._temporary_path is not None:
                self._temporary_path.unlink(missing_ok=True)
                self._temporary_path = None

