import tomllib
from collections.abc import Mapping
from dataclasses import dataclass
from functools import cache
from pathlib import Path
from typing import ClassVar, Self


@cache
def get_settings():
    """Read the project-level TOML settings once per process."""
    settings_path = Path(__file__).resolve().parents[2] / "settings.toml"
    with settings_path.open("rb") as stream:
        return tomllib.load(stream)


class _SettingsSection:
    section: ClassVar[str]

    @classmethod
    def from_dict(cls, values: Mapping[str, object]) -> Self:
        """Create settings from one section, accepting TOML or Python field names."""
        return cls(**{name.lower(): value for name, value in values.items()})

    @classmethod
    def from_toml(cls) -> Self:
        return cls.from_dict(get_settings()[cls.section])


@dataclass(frozen=True)
class LanderSettings(_SettingsSection):
    section = "lander"
    max_throttle: float
    min_throttle: float
    max_throttle_adjust_rate: float
    max_throttle_reduce_rate: float
    upright_angle: float
    apply_immediately: float
    sprite_red_threshold: int
    collision_sprite_filename: str
    collision_background_rgb: tuple[int, int, int]
    max_flame_length: int
    flame_origin_y: int
    flame_strokes: tuple[tuple[int, int], ...]
    max_abs_angle: float
    max_angle_change_rate: float
    lander_width: int
    lander_height: int

    def __post_init__(self):
        object.__setattr__(self, "collision_background_rgb", tuple(self.collision_background_rgb))
        object.__setattr__(self, "flame_strokes", tuple(tuple(stroke) for stroke in self.flame_strokes))


@dataclass(frozen=True)
class LanderPhysicsSettings(_SettingsSection):
    section = "lander_physics"
    vehicle_mass: float
    fuel_mass: float


@dataclass(frozen=True)
class SimulatorSettings(_SettingsSection):
    section = "simulator"
    initial_fuel: float
    reset_fuel: float
    landing_speed_limit: float
    landing_angle_tolerance: float
    planning_poll_ms: int
    running_step_delay_ms: int
    paused_step_delay_ms: int

