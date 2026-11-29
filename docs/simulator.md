# Simulator engine

The Python simulator runs inside Tkinter's event loop. [`Simulator`](../src/robo_lander/simulator.py) advances the flight, `Lander` applies control limits and owns the craft's pose, `LanderPhysics` advances velocity and fuel, and `Map` checks the craft against the terrain. The player supplies throttle and angle commands through the `Player` interface.

## Startup and timing

The launcher builds `SimulatorSettings`, `LanderSettings`, and `LanderPhysicsSettings` from [settings.toml](../src/robo_lander/settings.toml) and passes them to the simulator. Code that embeds the simulator can supply its own objects. Each settings class supports `from_toml()` and `from_dict()`, which takes the fields for that section. The simulator passes the lander settings through to the craft and route planner so their dimensions and limits agree.

The `simulate` command loads a map and creates the Tkinter window. The simulator creates the lander at the map's spawn with zero velocity, an angle of −90°, one million units of fuel, and initial throttle equal to the map's vertical gravity component. It checks the initial pose against the terrain to populate the display's collision diagnostics.

The simulator initializes the player in a background thread. Tkinter polls for progress and completion every 50 ms, so the monitor can repaint during initialization. When the player is ready, the simulator opens the route preview, starts the step callbacks in the paused state, and prompts for **R**. If initialization fails, the window title indicates failure and the **Errors** tab shows the exception.

Each `Simulator.step()` reads a monotonic clock in whole milliseconds and converts the elapsed time to seconds. While running, it performs these operations in order.

1. Call `player.control(dt)` and read its requested throttle and angle.
2. Apply those requests through the lander's rate-limited setters.
3. Move the lander using the resulting thrust and refresh the status panel.
4. Check collision at the updated pose. On contact, report a landing or crash and pause.

The callback schedules its next invocation after 10 ms while running and 1 ms while paused. These are scheduling delays. The actual time between callbacks, including processing and GUI delays, determines the size of each physics step. Paused callbacks update the clock and skip the flight step.

- **R** resumes and resets the step clock. **P** pauses.
- **N** restores the map spawn, angle −90°, zero velocity and throttle, and 100,000 units of fuel. It refreshes collision distances and leaves the simulator paused. The current player instance is retained.
- The source contains a `keyAction()` helper for **W/A/S/D**. The active step loop gets its commands from `Player`.

## Player, lander, and physics

`Player.control(dt)` updates the requested `throttle` and `theta`, which the simulator reads through `getThrottle()` and `getTheta()`. The player receives references to the lander, map, and monitor. The lander exposes position, velocity, acceleration, fuel, mass, and current control values through its getters. The player can also send messages to the monitor's Console and Errors tabs.

Coordinates use the screen convention. **x** increases to the right, **y** increases downward, and angles are measured in degrees from positive **x**. Thus −90° points up, 0° points right, and −180° points left. [`V`](../src/robo_lander/misc.py) stores floating-point components and handles vector math and polar conversion. Drawing and horizontal-contact checks use its integer coordinate helpers, which truncate toward zero and add one if the discarded fraction exceeds 0.5.

During a flight step, throttle moves toward its requested value by up to 10 units per second, then passes through the fuel and throttle limits. The nominal throttle range is 0 to 20. The angle request is clamped to −180° through 0°, and the angle moves toward it by up to 45° per second. Initialization and reset use the lander settings' `apply_immediately` value as the time-step argument to apply values immediately.

`Lander.move(dt)` turns the current throttle and angle into a thrust vector and passes it to `LanderPhysics.computeDisplacement()`. For a nonzero step, the calculation is:

```text
thrust      = throttle × (cos(theta), sin(theta))
mass        = 1 + fuel × fuel_mass
acceleration = map.gravity + thrust / mass
velocity    = velocity + acceleration × dt
fuel        = fuel - length(thrust) × dt
position    = position + velocity × dt
```

The trigonometric functions use the angle converted to radians. Position uses the updated velocity, which makes this semi-implicit Euler integration. Fuel mass defaults to zero, so the default flight uses mass 1 throughout. Fuel consumption is proportional to thrust and elapsed time. A zero-length step returns zero displacement and leaves the physics state alone.

## Maps and collision detection

A map supplies the spawn, gravity, and an ordered collection of terrain polylines. Each pair of consecutive points forms a segment. The map helper `getLandingBase()` returns the first segment whose endpoints have equal integer y coordinates. See [Map files](maps.md) for file formats, editor controls, and coordinate examples.

Each collision check uses the following geometry.

1. `Lander.getCollisionPoints()` samples the collision sprite at pixels other than opaque black by default. It centers those points on the craft, rotates them by the difference between `theta` and the configured `upright_angle`, and translates them to the current lander position.
2. For every segment in a terrain polyline, `Line.computeDistances()` projects each craft point onto the segment's supporting line. If the projection falls outside the segment according to the vector helper's endpoint and angle tests, it uses the nearer endpoint. The code stores the nearest craft point, its corresponding terrain point, and their distance for each segment.
3. `Map.checkCollision()` visits polylines in file order and tracks the shortest distance and its segment among those visited. It returns as soon as a polyline has any segment distance strictly below one pixel. Later polylines are skipped for that check, so ordering can matter where terrain pieces meet.

A contact counts as a successful landing when all three conditions hold.

| Check | Requirement |
| --- | --- |
| Angle | Strictly between −94° and −86° |
| Speed | Velocity magnitude strictly below 20 |
| Terrain | The tracked closest segment has equal integer y coordinates at its endpoints |

The contact check accepts any such horizontal segment. The landing-base helper is a separate lookup. A landing or crash pauses the simulator at the contact pose and leaves its velocity as calculated for that step. Collision samples only the updated pose, so a sufficiently large step can carry a craft point past a segment between checks.

## Display and diagnostics

The [`Monitor`](../src/robo_lander/gui.py) contains a 700 × 500 world canvas, a craft preview and status panel, and the Console and Errors tabs. The canvases schedule their own redraw callbacks on the Tkinter thread, targeting 60 FPS for the world view and 30 FPS for the preview. Display refresh continues while flight is paused.

The world canvas draws the lander using `lander.png` and shows thrust as a red flame. Terrain segments with exactly equal y coordinates appear blue, and other segments appear white. The tracked closest segment is drawn red. When a polyline's `printDistances` flag is enabled, segment distances under 130 pixels show a numeric label and a green line joining the closest points. The status panel displays the applied throttle and angle, position, velocity, acceleration, fuel, and mass.
