# Simulator engine

The desktop [`TkSimulationUI`](../src/robo_lander/ui/gui.py) owns the windows, input bindings, redraws, and Tkinter callbacks. [`TkSimulator`](../src/robo_lander/simulation/simulator.py) coordinates the flight, and [`Engine`](../src/robo_lander/core/engine.py) advances it. `Lander` applies control limits and owns the craft's pose, `LanderPhysics` advances velocity and fuel, and `BoxCollisionDetector` checks the craft against the map terrain.

## Startup and timing

The launcher builds `SimulatorSettings`, `LanderSettings`, and `LanderPhysicsSettings` from [settings.toml](../settings.toml) and passes them to the simulator. Code that embeds the simulator can supply its own objects. Each settings class supports `from_toml()` and `from_dict()`, which takes the fields for that section. The simulator passes the lander settings through to the craft and route planner so their dimensions and limits agree.

The `simulate` command loads a map and creates the Tkinter window. The simulator creates the lander at the map's spawn with zero velocity, an angle of âˆ’90Â°, one million units of fuel, and initial throttle equal to the map's vertical gravity component. It checks the initial pose against the terrain to populate the display's collision diagnostics.

The simulator initializes the player in a background thread. The GUI polls for progress and completion every 50 ms, so the monitor can repaint during initialization. When the player is ready, the GUI starts the step callbacks in the paused state and prompts for **R**. A freshly computed route also opens a preview. If initialization fails, the window title indicates failure and the **Errors** tab shows the exception.

The desktop and headless simulators both implement the [`BaseSimulator`](../src/robo_lander/simulation/simulator.py) interface. Construction sets up the map, lander, engine, and timeline logger. `step()` advances one tick and returns the engine's result. `run()` drives the runner's loop, and `close()` finalizes its timeline.

The desktop `TkSimulator` uses a monotonic clock in whole milliseconds. `HeadlessSimulator` uses its configured fixed time step. Both runners choose their own elapsed time before the shared step performs these operations.

1. Capture the current flight state and call `player.control(state, dt)` to get a flight action.
2. Pass a `FlightAction` and the elapsed time to `Engine.step()`. The engine applies the lander's rate limits, advances physics, and checks the new pose against the terrain.
3. Return the result to the interface. The desktop GUI refreshes telemetry and displays flight events. The simulator pauses on a landing or crash.

The Tkinter callback schedules its next invocation after 10 ms while running and 1 ms while paused. These are scheduling delays. The actual time between desktop callbacks, including processing and GUI delays, determines the size of each physics step. Paused desktop calls to `step()` update the clock and return `None`.

- **R** resumes and resets the step clock. **P** pauses.
- **N** restores the map spawn, angle âˆ’90Â°, zero velocity and throttle, and 100,000 units of fuel. It refreshes collision distances and leaves the simulator paused. The current player instance is retained.

The GUI translates these keys into `resume()`, `pause()`, and `reset()` commands on the simulator. The pilot supplies flight actions to the simulator, which passes them to the engine with the elapsed time.

## Player, lander, and physics

`Player.control(state, dt)` takes an immutable `FlightState` and the elapsed time, then returns a `FlightAction` with the requested throttle and angle. The pilot uses the map, lander settings, and a logging callback. The desktop GUI uses the planned grid for its preview when the pilot computes a fresh route.

Coordinates use the screen convention. **x** increases to the right, **y** increases downward, and angles are measured in degrees from positive **x**. Thus âˆ’90Â° points up, 0Â° points right, and âˆ’180Â° points left. [`V`](../src/robo_lander/utils/geometry.py) stores floating-point components and handles vector math and polar conversion. Drawing and horizontal-contact checks use its integer coordinate helpers, which truncate toward zero and add one if the discarded fraction exceeds 0.5.

During a flight step, throttle moves toward its requested value by up to 10 units per second, then passes through the fuel and throttle limits. The nominal throttle range is 0 to 20. The angle request is clamped to âˆ’180Â° through 0Â°, and the angle moves toward it by up to 45Â° per second. The lander stores the requested controls and applies them in `Lander.step(dt)` before advancing physics. Initialization and simulator reset set the starting angle and throttle directly.

`Lander.move(dt)` turns the current throttle and angle into a thrust vector and passes it to `LanderPhysics.computeDisplacement()`. For a nonzero step, the calculation is:

```text
thrust      = throttle Ã— (cos(theta), sin(theta))
mass        = 1 + fuel Ã— fuel_mass
acceleration = map.gravity + thrust / mass
velocity    = velocity + acceleration Ã— dt
fuel        = fuel - length(thrust) Ã— dt
position    = position + velocity Ã— dt
```

The trigonometric functions use the angle converted to radians. Position uses the updated velocity, which makes this semi-implicit Euler integration. Fuel mass defaults to zero, so the default flight uses mass 1 throughout. Fuel consumption is proportional to thrust and elapsed time. A zero-length step returns zero displacement and leaves the physics state alone.

## Maps and collision detection

A map supplies the spawn, gravity, and an ordered collection of terrain polylines. Each pair of consecutive points forms a segment. The map helper `getLandingBase()` returns the first segment whose endpoints have equal integer y coordinates. See [Map files](maps.md) for file formats, editor controls, and coordinate examples.

Each collision check uses the following geometry.

1. The desktop and headless runners read the collision sprite into active pixel coordinates and supply them to the lander. Opaque black is the default background. The lander stores these coordinates relative to the sprite center in a `PointSet2D`. `Lander.compute_world_collision_points()` rotates the stored points by the difference between `theta` and the configured `upright_angle` and translates them to the current lander position.
2. For every segment in a terrain polyline, `BoxCollisionDetector.detect()` projects each craft point onto the segment's supporting line. If the projection falls outside the segment according to the vector helper's endpoint and angle tests, it uses the nearer endpoint. The result includes the nearest craft point, its corresponding terrain point, and their distance for each measured segment.
3. The detector visits polylines in file order and tracks the shortest distance and its segment among those visited. It returns as soon as a polyline has any segment distance strictly below one pixel. Later polylines are skipped for that check, so ordering can matter where terrain pieces meet.

Pass a `collision_detector` to the engine or either runner to supply a different detector. The engine uses the result to classify flight events. The desktop uses the measurements from the latest check to draw its distance overlays.

A contact counts as a successful landing when all three conditions hold.

| Check | Requirement |
| --- | --- |
| Angle | Strictly between âˆ’94Â° and âˆ’86Â° |
| Speed | Velocity magnitude strictly below 20 |
| Terrain | The tracked closest segment has equal integer y coordinates at its endpoints |

The contact check accepts any such horizontal segment. The landing-base helper is a separate lookup. A landing or crash pauses the simulator at the contact pose and leaves its velocity as calculated for that step. Collision samples only the updated pose, so a sufficiently large step can carry a craft point past a segment between checks.

## Display and diagnostics

The [`Monitor`](../src/robo_lander/ui/gui.py) contains a 700 Ã— 500 world canvas, a craft preview and status panel, and the Console and Errors tabs. The canvases schedule their own redraw callbacks on the Tkinter thread, targeting 60 FPS for the world view and 30 FPS for the preview. Display refresh continues while flight is paused.

The world canvas draws the lander using `lander.png` and shows thrust as a red flame. Terrain segments with exactly equal y coordinates appear blue, and other segments appear white. The tracked closest segment is drawn red. When a polyline's `printDistances` flag is enabled, segment distances under 130 pixels show a numeric label and a green line joining the closest points. The status panel displays the applied throttle and angle, position, velocity, acceleration, fuel, and mass.

## Engine step contract

[`Engine.step(action, dt) -> StepResult`](../src/robo_lander/core/engine.py) takes elapsed time in seconds. A `FlightAction` contains the requested throttle and angle in degrees. The result contains an immutable `FlightState` with position, velocity, acceleration, applied throttle and angle, fuel, and mass. The vector fields hold pairs of numbers, so a saved snapshot is independent of the live lander. `StepResult.events` is empty during ordinary flight and carries a landing or crash event on contact.

To step without Tkinter, construct a `Lander` with its physics instance and `collision_pixels`, an iterable of active `(x, y)` pixel coordinates measured from the sprite's top left. Pass the map and the lander to `Engine`. The [baseline tests](../tests/test_simulator_step.py) exercise the same update order, physics results, and contact rules with plain geometry and an explicit time step.

## Flight timelines

Both runners create a timeline by default in the repository's `tmp/timelines/` directory. A run of `maze` writes `maze_temp.json` as a JSON array. The headless runner finalizes it when the run ends, and the desktop runner finalizes it when the window closes. A completed default recording replaces the prior one for the same map.

```shell
uv run robo-lander-python simulate-headless maze
uv run robo-lander-python simulate maze -o maze-desktop.json
uv run robo-lander-python simulate-headless maze -o maze-headless.jsonl
```

The headless command uses the same autopilot, physics, and collision sprite as the desktop app. It advances without sleeping, using a fixed time step of 0.01 seconds by default. Change it with `--dt`, or use `--max-steps` to override the default limit of 100,000 steps. The command stops on contact or when it reaches the step limit.

Each timeline starts with the initial state at step zero. Later records contain the step number, simulated time in seconds, requested action, applied flight state, and events. An explicit `-o` path must name a new file. Use a `.jsonl` suffix for the existing one-record-per-line format. Code can also supply a `timeline_logger` to either runner. Route caching is independent of the timeline path.

