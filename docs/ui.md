# User interface

Run the simulator from the repository root. Omit the map argument to use `maze2`, or pass a map name or path to fly a different map.

```shell
uv run robo-lander-python simulate
uv run robo-lander-python simulate simple.json
```

## Simulator

The window opens in **Planning Route**. Follow progress in the **Console**. When the title changes to **Paused**, click the main simulator window and press **R** to let the autopilot fly. If the title says **Route Planning Failed**, open the **Errors** tab for details.

| Area | What it shows |
| --- | --- |
| Flight view | The craft, its red thrust flame, and the terrain. Horizontal segments are blue, other segments are white, and the closest segment found by the collision check is highlighted red. Enabled distance overlays show a number and a green line between the closest points. The FPS counter measures redraws. |
| Craft preview | A centered, enlarged view of the lander that shows its current tilt and thrust. |
| Controls | The throttle and angle currently applied by the lander. An angle of âˆ’90Â° points straight up. |
| Current status | The craft's map position **X/Y**, angle, and remaining fuel. |
| Velocity | **X/Y** are the velocity components, **D** is speed, and **A** is the direction of travel in degrees. **AccX/AccY** are acceleration components. The panel also shows mass. Positive **X** points right and positive **Y** points down. |
| Console and Errors | Scrollable logs. The Console shows planning progress, waypoint counts, pause and resume messages, and the landing or crash result. Errors shows details such as a planning exception. |

When the pilot computes a fresh route, the separate **Path Planner** window shows it over the planning grid. It stays fixed while the craft flies. Minimize it to return to the flight view. Closing that preview also closes the simulator in this version. Cached routes open directly to the flight view. To view a plan by itself, run `uv run robo-lander-python path-planner simple.json`.

| Key | Action in the main simulator window |
| --- | --- |
| **R** | Start or resume the autopilot after planning finishes. |
| **P** | Pause the flight. |
| **N** | Return the craft to the spawn and pause. To replay with a fresh autopilot, restart the simulator. |

The autopilot handles steering and throttle. A collision pauses the flight and records the outcome in the Console. See [Simulator engine](simulator.md) for how the display gets its values and [Custom player](player.md) for how the craft follows the route.

## Map maker

```shell
uv run robo-lander-python map-maker
```

The editor opens on a black 700 Ã— 500 canvas. The crosshair and coordinate readout follow the cursor. A red circle marks the spawn, and the red text in the upper left shows gravity as entered in the editor. Finished terrain is blue where horizontal and white elsewhere. A line in progress is cyan where horizontal and dark gray elsewhere.

### Make and fly a simple map

1. **Draw the pad.** Use the cursor coordinates to left-click near `(250, 400)`, then `(450, 400)`. Give both points the same **y** value. Middle-click to finish the line. The planner selects the first horizontal segment, so draw the pad left to right before adding other horizontal terrain.
2. **Set the spawn.** Move the cursor to a clear spot above the pad, such as `(350, 100)`, and press **P**. The red circle moves to that spot.
3. **Set gravity.** The default pulls the craft downward. To set it yourself, press **G** and enter `0 -10`. The dialog takes two space-separated values and uses negative vertical gravity for downward pull.
4. **Save and fly.** Press **S**, save as `practice.json` in `maps/`, then run `uv run robo-lander-python simulate practice.json`. Wait for **Paused** and press **R** in the simulator.

| Editor input | Action |
| --- | --- |
| Left-click | Add a point to the current polyline. |
| Right-click | Remove the most recent pending point. |
| Middle-click | Finish the current polyline once it has at least two points. |
| **P** | Set the spawn at the cursor. |
| **G** | Open the gravity dialog. |
| **S** | Save a JSON map. Finish the current polyline first to avoid adding it again on a later save. |
| **L** | Open a JSON or original Java map. |
| **N** | Clear the map and restore the default spawn and gravity. |
| **C** | Close the editor. |

See [Map files](maps.md) for the stored coordinates, JSON fields, and legacy map compatibility.

