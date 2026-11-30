# Robo Lander

A direct Python port of the Java Robo Lander simulator, autopilot, path planner, and map editor. It uses Python 3.13 and Tkinter.

```shell
uv run robo-lander-python map-maker
uv run robo-lander-python simulate maze2
uv run robo-lander-python path-planner simple
```

In the map editor, left-click to add a point, right-click to undo the last point, and middle-click to commit a line. The planner uses the first horizontal segment as its landing pad. Draw that segment from left to right and leave room around the craft and the pad. The map is 700 Ã— 500.

- **Map editor** â€” `p` sets the starting point at the cursor, `g` sets gravity, `s` saves, `l` loads, `n` clears the map, and `c` closes the editor.
- **Simulator** â€” Shows route-planning progress in the Console, then switches to Paused. Press `r` to run, `p` to pause, and `n` to reset.

The simulator defaults to `maps/maze2`. Pass a name from `maps/` or an explicit file path to choose another map. The editor opens in `maps/`, reads original Java maps and JSON maps, and saves in JSON. Settings are loaded from the project-root `settings.toml`; sprites are loaded from the project-root `res/` directory.

On Windows, the launcher checks the base Python installation for Tcl/Tk. Install Python with Tcl/Tk support if those files are missing.

