from pathlib import Path


PACKAGE_DIR = Path(__file__).resolve().parent
PROJECT_DIR = PACKAGE_DIR.parents[1]
MAPS_DIR = PROJECT_DIR / "maps"
PROJECT_RES = PROJECT_DIR / "res"


def map_path(path):
    path = Path(path)
    if not path.is_absolute() and len(path.parts) == 1:
        bundled_map = MAPS_DIR / path
        if bundled_map.is_file():
            return bundled_map
    return path


def sprite_path(name):
    source = PROJECT_RES / name
    if source.is_file():
        return source
    return PACKAGE_DIR / "res" / name
