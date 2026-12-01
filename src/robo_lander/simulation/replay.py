"""Build self-contained browser replays from recorded flights."""
import base64
import json
from pathlib import Path

from ..settings import LanderSettings
from ..utils.paths import MAPS_DIR, PROJECT_RES


def _read_timeline(path: Path):
    text = path.read_text(encoding="utf-8")
    if path.suffix.lower() == ".jsonl":
        records = [json.loads(line) for line in text.splitlines() if line.strip()]
    else:
        records = json.loads(text)
    if not isinstance(records, list) or not records or "state" not in records[0]:
        raise ValueError("Timeline must contain a non-empty list of state records")
    return records


def build_replay_html(timeline_path, map_path=None, output_path=None):
    timeline_path = Path(timeline_path)
    records = _read_timeline(timeline_path)
    if map_path:
        map_path = Path(map_path)
        if not map_path.is_absolute() and not map_path.is_file():
            candidate = MAPS_DIR / map_path
            if candidate.is_file():
                map_path = candidate
    else:
        map_path = MAPS_DIR / f"{timeline_path.name.split('_')[0]}.json"
    map_data = json.loads(map_path.read_text(encoding="utf-8"))
    settings = LanderSettings.from_toml()
    sprite = base64.b64encode((PROJECT_RES / "lander.png").read_bytes()).decode("ascii")
    payload = {"timeline": records, "map": map_data,
               "sprite": f"data:image/png;base64,{sprite}",
               "lander": {"width": settings.lander_width, "height": settings.lander_height,
                          "uprightAngle": settings.upright_angle, "maxThrottle": settings.max_throttle,
                          "maxFlameLength": settings.max_flame_length, "flameOriginY": settings.flame_origin_y,
                          "flameStrokes": settings.flame_strokes}}
    template_path = Path(__file__).resolve().parents[2] / "replay.html"
    # The repository template is outside the package; support installed source layouts too.
    if not template_path.is_file():
        template_path = Path(__file__).resolve().parents[3] / "replay.html"
    html = template_path.read_text(encoding="utf-8")
    marker = '<script id="embeddedReplay" type="application/json">null</script>'
    html = html.replace(marker, '<script id="embeddedReplay" type="application/json">' +
                        json.dumps(payload, separators=(",", ":")).replace("<", "\\u003c") +
                        "</script>")
    output_path = (Path(output_path) if output_path else
                   timeline_path.resolve().parents[1] / "replays" / f"{timeline_path.stem}_replay.html")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(html, encoding="utf-8")
    return output_path
