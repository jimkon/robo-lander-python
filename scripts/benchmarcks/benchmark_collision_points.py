"""Benchmark the legacy and current transforms on the configured collision sprite.

Run from the project root with `uv run python scripts/benchmarcks/benchmark_collision_points.py`.
"""

import argparse
from functools import partial
from random import Random
from statistics import median
from time import perf_counter_ns

from robo_lander.settings import LanderSettings
from robo_lander.utils.geometry import PointSet2D, V, rotate_and_translate_points
from robo_lander.utils.sprites import load_collision_pixels


SEED = 20261207


def make_poses(count, angle_limit):
    rng = Random(SEED)
    poses = [(V(0, 0), -angle_limit), (V(512.5, 384.5), 0), (V(1024, 768), angle_limit)]
    poses.extend(
        (V(rng.uniform(0, 1024), rng.uniform(0, 768)), rng.uniform(-angle_limit, angle_limit))
        for _ in range(count - len(poses))
    )
    return poses[:count]


def run_sweep(transform, poses):
    for position, angle in poses:
        transform(target_origin=position, angle_degrees=angle)


def benchmark(implementations, poses, repeat):
    samples = {name: [] for name, _ in implementations}
    for _, transform in implementations:
        run_sweep(transform, poses[:1000])

    for sweep in range(repeat):
        order = implementations if sweep % 2 == 0 else implementations[::-1]
        for name, transform in order:
            start = perf_counter_ns()
            run_sweep(transform, poses)
            samples[name].append((perf_counter_ns() - start) / len(poses) / 1000)
    return samples


def compare_points(legacy, current, poses):
    max_coordinate_delta = 0.0
    pixel_mismatches = 0
    for position, angle in poses:
        legacy_points = legacy(target_origin=position, angle_degrees=angle)
        current_points = current(target_origin=position, angle_degrees=angle)
        for old, new in zip(legacy_points, current_points, strict=True):
            max_coordinate_delta = max(
                max_coordinate_delta,
                abs(old.getX() - new.getX()),
                abs(old.getY() - new.getY()),
            )
            pixel_mismatches += (old.getIntX(), old.getIntY()) != (new.getIntX(), new.getIntY())
    return max_coordinate_delta, pixel_mismatches


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--poses", type=int, default=10_000, help="Poses per sweep (default: 10000)")
    parser.add_argument("--repeat", type=int, default=9, help="Sweeps per implementation (default: 9)")
    args = parser.parse_args()
    if args.poses < 1 or args.repeat < 1:
        parser.error("--poses and --repeat must be positive")

    settings = LanderSettings.from_toml()
    pixels = load_collision_pixels(settings)
    center = ((settings.lander_width - 1) / 2, (settings.lander_height - 1) / 2)
    poses = make_poses(args.poses, settings.max_abs_angle)
    legacy = partial(rotate_and_translate_points, pixels, source_origin=center)
    current = PointSet2D(pixels, source_origin=center).to_world
    implementations = (("Legacy scalar", legacy), ("PointSet2D.to_world", current))

    print(f"{settings.collision_sprite_filename}, {settings.lander_width}x{settings.lander_height}, "
          f"{len(pixels)} collision pixels, {len(poses):,} poses, {args.repeat} sweeps, seed={SEED}", flush=True)
    samples = benchmark(implementations, poses, args.repeat)
    for name, timings in samples.items():
        print(f"{name:<20} {median(timings):.3f} us/pose "
              f"(range {min(timings):.3f}-{max(timings):.3f})")
    legacy_us, current_us = (median(timings) for timings in samples.values())
    print(f"PointSet2D time change relative to legacy: {(current_us / legacy_us - 1) * 100:+.1f}%")

    delta, mismatches = compare_points(legacy, current, poses)
    print(f"Max coordinate delta: {delta:.3g} px")
    print(f"Rounded-pixel mismatches: {mismatches:,}/{len(poses) * len(pixels):,}")


if __name__ == "__main__":
    main()
