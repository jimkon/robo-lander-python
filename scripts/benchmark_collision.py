"""Benchmark detect() on one craft pixel at a time across the bundled maps.

Run from the project root with `uv run python scripts/benchmark_collision.py`.
Use `--stride 20` for a quick sample or `--help` to see the available filters.
"""

import argparse
from itertools import batched
from statistics import median
from time import perf_counter

from tqdm import tqdm

from robo_lander.core.collision import (
    BoxCollisionDetector,
    FastPixelDistanceCollisionDetector,
    HashMapCollisionDetector,
)
from robo_lander.core.constants import MAP_HEIGHT, MAP_WIDTH
from robo_lander.core.landers import Lander
from robo_lander.core.physics import LanderPhysics
from robo_lander.maps.model import Map
from robo_lander.utils.geometry import V
from robo_lander.utils.paths import MAPS_DIR, map_path


DETECTORS = {
    "box": BoxCollisionDetector,
    "hash": HashMapCollisionDetector,
    "fast": FastPixelDistanceCollisionDetector,
}


def pixel_queries(terrain, stride):
    vertices = [point for line in terrain.getLines() for point in line.getPoints()]
    min_x, max_x = 0, MAP_WIDTH - 1
    min_y, max_y = 0, MAP_HEIGHT - 1
    for point in vertices:
        x, y = point.getIntX(), point.getIntY()
        min_x, max_x = min(min_x, x), max(max_x, x)
        min_y, max_y = min(min_y, y), max(max_y, y)
    return [
        (V(x, y),)
        for y in range(min_y, max_y + 1, stride)
        for x in range(min_x, max_x + 1, stride)
    ]


def benchmark(detector, terrain, query_batches, pixel_count, repeat, progress, label):
    detect = detector.detect
    elapsed = []
    for sweep in range(1, repeat + 1):
        progress.set_description_str(f"{label} sweep {sweep}/{repeat}", refresh=False)
        progress.reset(total=pixel_count)
        hits = 0
        sweep_seconds = 0.0
        for batch in query_batches:
            start = perf_counter()
            for craft_points in batch:
                hits += detect(terrain, craft_points).contact
            sweep_seconds += perf_counter() - start
            progress.update(len(batch))
        elapsed.append(sweep_seconds)
    return median(elapsed), hits


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("maps", nargs="*", help="Map names or paths (default: all bundled files)")
    parser.add_argument("--detector", choices=DETECTORS, action="append",
                        help="Detector to run, repeatable (default: all three)")
    parser.add_argument("--stride", type=int, default=1, help="Pixel spacing in each axis (default: 1)")
    parser.add_argument("--repeat", type=int, default=1, help="Sweeps per detector; report the median (default: 1)")
    args = parser.parse_args()
    if args.stride < 1 or args.repeat < 1:
        parser.error("--stride and --repeat must be positive")

    paths = [map_path(path) for path in args.maps] or sorted(
        path for path in MAPS_DIR.iterdir() if path.is_file() and path.suffix in ("", ".json")
    )
    if not paths:
        parser.error("no maps found")
    detector_names = args.detector or DETECTORS

    print(f"One detect() call per sampled pixel, stride={args.stride}, repeats={args.repeat}", flush=True)
    print(f"{'Map':<22} {'Detector':<8} {'Pixels':>9} {'Hits':>8} {'Setup ms':>10} "
          f"{'Sweep s':>10} {'us/call':>10}", flush=True)
    with tqdm(unit="px", leave=False) as progress:
        for path in paths:
            terrain = Map.load(path.resolve())
            queries = pixel_queries(terrain, args.stride)
            query_batches = list(batched(queries, 1024))
            pixel_count = len(queries)
            gravity = terrain.getGravity()
            lander = Lander(terrain.getStartingX(), terrain.getStartingY(), 0, 0,
                            LanderPhysics(1, V(0, 0), gravity), collision_pixels=((0, 0),))
            for name in detector_names:
                detector_class = DETECTORS[name]
                start = perf_counter()
                detector = BoxCollisionDetector() if name == "box" else detector_class(terrain, lander)
                setup_ms = (perf_counter() - start) * 1_000
                elapsed, hits = benchmark(
                    detector, terrain, query_batches, pixel_count, args.repeat, progress, f"{path.name} {name}"
                )
                progress.write(
                    f"{path.name:<22} {name:<8} {pixel_count:>9,} {hits:>8,} {setup_ms:>10.3f} "
                    f"{elapsed:>10.3f} {elapsed * 1_000_000 / pixel_count:>10.3f}"
                )


if __name__ == "__main__":
    main()
