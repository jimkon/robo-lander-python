# Robo Lander

A direct Python port of the Java Robo Lander simulator, autopilot, path planner, and map editor. It uses Python 3.13 and Tkinter.

```shell
uv run robo-lander-python map-maker
uv run robo-lander-python simulate maze2
uv run robo-lander-python simulate-headless maze2
uv run robo-lander-python replay-html tmp/timelines/maze2_temp.json
uv run robo-lander-python path-planner simple
```

In the map editor, left-click to add a point, right-click to undo the last point, and middle-click to commit a line. The planner uses the first horizontal segment as its landing pad. Draw that segment from left to right and leave room around the craft and the pad. The map is 700 Ã— 500.

- **Map editor** â€” `p` sets the starting point at the cursor, `g` sets gravity, `s` saves, `l` loads, `n` clears the map, and `c` closes the editor.
- **Simulator** â€” Shows route-planning progress in the Console, then switches to Paused. Press `r` to run, `p` to pause, and `n` to reset.

The simulator defaults to `maps/maze2`. Pass a name from `maps/` or an explicit file path to choose another map. The editor opens in `maps/`, reads original Java maps and JSON maps, and saves in JSON. Settings are loaded from the project-root `settings.toml`; sprites are loaded from the project-root `res/` directory.

On Windows, the launcher checks the base Python installation for Tcl/Tk. Install Python with Tcl/Tk support if those files are missing.

## Browser timeline replays

Both `simulate` and `simulate-headless` record a timeline and create a standalone replay page when the flight ends. Replays are written to `tmp/replays/` by default. Open the generated `.html` file directly in a browser; it contains the timeline, map, and lander sprite, so it does not need a server or separate asset files.

You can also convert an existing timeline:

```shell
uv run robo-lander-python replay-html tmp/timelines/maze2_temp.json
```

The command writes `tmp/replays/maze2_temp_replay.html`. It infers the map from the part of the timeline filename before the first underscore, so `maze2_temp.json` uses `maps/maze2.json`. You can provide explicit paths when needed:

```shell
uv run robo-lander-python replay-html path/to/flight.json --map path/to/map.json --output path/to/replay.html
```

The replay page has Play/Pause, a step slider, playback speed choices, and a **Smooth graphics** checkbox. Turn smoothing off for sharper pixel edges or on for softer rotated sprites. When changing the replay template in `res/replay.html`, regenerate existing replay pages to apply the update.

