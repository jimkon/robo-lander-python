"""Convert the repository's legacy Java maps to JSON side by side."""

from pathlib import Path

from robo_lander.legacy_map import JAVA_MAP_HEADER
from robo_lander.paths import MAPS_DIR
from robo_lander.simulator import Map


def main():
    for source in sorted(MAPS_DIR.iterdir()):
        if not source.is_file():
            continue
        with source.open("rb") as stream:
            if stream.read(len(JAVA_MAP_HEADER)) != JAVA_MAP_HEADER:
                continue

        destination = Path(f"{source}.json")
        if destination.exists():
            print(f"Skipped {destination.name} (already exists)")
            continue

        Map.load(source).save(destination)
        print(f"Converted {source.name} to {destination.name}")


if __name__ == "__main__":
    main()
