# Performance improvements

Benchmarks run on 7 December 2026 on Windows with Python 3.13 and an Intel Core i7-12700K.

## Collision point transforms

`Lander.getCollisionPoints()` became `compute_world_collision_points()`. It maps the collision sprite's pixels to the lander's current position and angle relative to upright. The original scalar math remains available as `rotate_and_translate_points()` for compatibility tests.

- `PointSet2D` subtracts the sprite center once at construction and stores the local coordinates.
- `PointSet2D.to_world()` rotates and translates those coordinates with NumPy, preserving fractional angles.
- `.tolist()` converts the output array to Python floats in bulk before the method creates the `V` objects used by collision detection.

### Current collision sprite

The benchmark uses the configured 21 × 21 `collision-lander.png` with 66 active collision pixels. Both implementations process the same 10,000 seeded poses. Positions range from 0 to 1,024 on X and 0 to 768 on Y, with angles from −90° to +90° relative to upright. The benchmark warms both implementations and alternates their timing order across nine sweeps. Timings include output object creation and exclude sprite loading, pose generation, and the one-time point-set setup.

| Implementation | Median µs per pose | Sweep range µs per pose |
| --- | ---: | ---: |
| Legacy scalar | 13.325 | 13.220–13.601 |
| `PointSet2D.to_world()` with `.tolist()` | 12.373 | 12.215–12.451 |

The current transform took **7.1% less time**. All 660,000 rounded collision points matched, and the largest unrounded coordinate difference was 2.27 × 10⁻¹³ pixels.

### Where the time went

Before the bulk conversion, an earlier 10,000-pose comparison measured 21.04 µs per pose for `PointSet2D` and 13.61 µs for the scalar function. A separate 5,000-pose diagnostic measured 7.18 µs to produce Python coordinate pairs in the scalar loop and 5.30 µs using NumPy plus `.tolist()`. Creating 66 `V` objects from existing pairs took 7.44 µs. That shared cost reduces the impact of faster coordinate math on the full transform.

Run from the project root. [Sprite-transform benchmark](../scripts/benchmarcks/benchmark_collision_points.py)

```powershell
uv run python scripts/benchmarcks/benchmark_collision_points.py
```

## Collision detection

The fast pixel detectors precompute terrain pixels for walls and horizontal landing segments. Sequential mode checks craft pixels in order and can return on first contact. Grouped mode broadcasts the craft pixels against all points in each terrain set, then selects the first hit.

The benchmark swept 10 × 10 masks across all 19 bundled map files at stride 40. Each detector made 234 calls per sweep and ran three sweeps per file. The table gives the time per call from each file's median sweep. Detector setup and query generation are outside the timed calls.

Run from the project root. [Collision detector benchmark](../scripts/benchmarcks/benchmark_collision.py)

```powershell
uv run python scripts/benchmarcks/benchmark_collision.py --box-size 10 --stride 40 --repeat 3
```

| Map file | Hits | Sequential µs/call | Grouped µs/call |
| --- | ---: | ---: | ---: |
| `map1` | 10 | 2307.660 | 3267.029 |
| `map1.json` | 10 | 2349.650 | 3072.956 |
| `map3` | 6 | 1790.761 | 1969.401 |
| `map3.json` | 6 | 1809.541 | 1911.984 |
| `map4` | 20 | 3931.388 | 5852.818 |
| `map4.json` | 20 | 3899.202 | 5942.635 |
| `maze` | 17 | 3420.973 | 5580.424 |
| `maze.json` | 17 | 3406.532 | 5599.810 |
| `maze2` | 26 | 4046.855 | 6944.543 |
| `maze2.json` | 26 | 4071.046 | 20053.991 |
| `mount` | 4 | 2157.729 | 2615.152 |
| `mount.json` | 4 | 2137.996 | 2623.805 |
| `rocks` | 27 | 3249.345 | 5453.584 |
| `rocks.json` | 27 | 3254.532 | 5468.919 |
| `simple` | 0 | 1297.454 | 620.224 |
| `simple.json` | 0 | 1307.529 | 616.282 |
| `super-simple.json` | 2 | 1321.653 | 646.855 |
| `tunnel` | 25 | 4162.663 | 7076.643 |
| `tunnel.json` | 25 | 4202.838 | 7111.617 |

Across 4,446 calls per detector, sequential averaged **2.849 ms per call** and grouped averaged **4.865 ms per call**, using the per-file medians. Both reported 272 hits and had the same hit count on every file. Grouped was faster on `simple`, `simple.json`, and `super-simple.json`. Sequential was faster on the other 16 files.

The initial `maze2.json` grouped median of 20.054 ms per call was unusually high. A rerun with the same settings measured 4.019 ms sequential and 6.759 ms grouped. The table and aggregate retain the original sweep.

### Hash-map lookup and legacy box detector

The hash-map detector builds a lookup from terrain pixels to segments once, then checks each rounded craft pixel against that map. The legacy box detector projects craft points onto terrain segments and returns distance measurements.

A supplemental run on `map1.json` used the same 10 × 10 mask, stride 40, and three sweeps. The run registered the already-imported box and hash classes in the benchmark's `DETECTORS` mapping in memory.

| Detector | Hits / 234 calls | Setup ms | Median µs per call |
| --- | ---: | ---: | ---: |
| Legacy box | 10 | 0.001 | 12,500.253 |
| Hash map | 10 | 1.289 | 36.299 |

The hash-map lookup was about **344× as fast per call** on this sample. Hash checks exact rounded-pixel overlap, while box checks for a distance strictly below one pixel and returns diagnostics. The matching hit count applies to this sampled grid.
