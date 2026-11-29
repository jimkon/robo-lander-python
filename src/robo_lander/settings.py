import tomllib
from functools import cache
from importlib.resources import files


@cache
def get_settings():
    """Read the application's bundled TOML settings once per process."""
    with files("robo_lander").joinpath("settings.toml").open("rb") as stream:
        return tomllib.load(stream)
