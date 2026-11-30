# Map files

The Python map maker always saves maps as JSON. The map maker and the simulator can both open JSON maps and original Java binary maps.

Both formats are available in [`maps/`](../maps/). The simulator defaults to the original `maze2` file. Pass a map name or file path to choose a different file, for example `uv run robo-lander-python simulate simple.json`.

## Editing a map

Run `uv run robo-lander-python map-maker`. Left-click to add a point, right-click to remove the last pending point, and middle-click to finish the polyline. Press `p` to set the spawn at the cursor and `g` to enter gravity. Press `s` to save or `l` to load. Saving also includes any pending polyline with at least two points. To convert an original map, open it and save it under a new `.json` filename.

The editor and planner use a 700 Ã— 500 grid. The origin is at the top left, with **x** increasing rightward and **y** increasing downward. The editor negates the vertical gravity entered in its dialog, so entering `0 -10` stores `[0, 10]` and pulls the lander down.

## JSON format

```json
{
  "gravity": [0, 10],
  "start": [350, 100],
  "lines": [
    {
      "points": [[250, 400], [450, 400]],
      "printDistances": true
    }
  ]
}
```

- `gravity` is the acceleration vector `[gx, gy]` in the simulator's coordinate system. `start` is the spawn position `[x, y]` in pixels.
- `lines` is an ordered list of polylines. Each pair of consecutive `points` forms a terrain segment. `printDistances` is a per-line boolean that controls the distance overlay.
- The planner uses the first segment with equal rounded y coordinates as the landing pad. Draw it left to right and give it enough width and clearance for the lander. Line and point order therefore matter.

## Original Java format

The Java editor saved a serialized `simulator.Map` object using `ObjectOutputStream`. The stream contains the spawn, gravity, map bounds, and a `Vector` of `misc.Line` objects. Each line contains its `misc.V` points, the distance-overlay flag, and arrays used for distance calculations.

Python's [`Map.load()`](../src/robo_lander/maps/model.py) checks for the Java stream header `AC ED 00 05`. For those files, [[`legacy.py`](../src/robo_lander/maps/legacy.py)](../src/robo_lander/maps/legacy.py) extracts the same fields used by JSON. Other files are read as JSON. Both paths rebuild the map and its line objects, which derive their bounds and initialize distance data. The filename extension plays no role in format detection. `Map.save()` always writes UTF-8 JSON.

