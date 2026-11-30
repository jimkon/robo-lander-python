# Custom player

The original autopilot has two phases. `PathPlanner` turns the spawn and terrain into a sequence of waypoints. `Pilot` then steers through those waypoints and switches to upright descent near the landing pad. Both classes live in [[`player.py`](../src/robo_lander/solutions/player.py)](../src/robo_lander/solutions/player.py).

## Planning the route

1. **Find the approach.** The planner starts at the map's spawn and uses the first horizontal terrain segment as the landing pad. It takes the pad's midpoint as a reference and marks a goal area over the interior of the pad, with room for the craft on either side.
2. **Mark terrain clearance.** It rasterizes the terrain onto a 700 Ã— 500 grid and marks cells around each segment as obstacles. The buffer accounts for the lander's size plus an extra safety gap.
3. **Propagate distance from the goal.** Starting at the goal, the planner spreads costs through neighboring cells. Horizontal and vertical steps cost 1 and diagonal steps cost about 1.414. This gives the route search a field that leads back toward the pad.
4. **Trace and shorten the route.** From the spawn, the planner repeatedly picks the cheapest of the four cardinal neighbors it can move to. The walk stops when it reaches a zero-cost goal cell. The final goal cell is omitted from the waypoint list. To shorten the route, the planner repeatedly jumps to the furthest later point it can reach along a straight line through cells marked free of obstacles.
5. **Keep the widest successful clearance.** At startup, the pilot tries progressively larger safety gaps, beginning at zero and going up to 20 pixels. It stops increasing the gap at the first failed route or after the maximum. It then rebuilds the route at the last successful gap and keeps the shortened waypoints. These repeated planning passes account for the startup wait.

The grid describes where the **center of the craft** can go. Widening the walls lets the planner test a route by looking at the cells the center passes through. A larger gap adds room around the craft, but it can also close a narrow passage on the grid. Trying several gaps lets the pilot use that passage if it needs to.

The distance field works backward from the pad. The planner starts with zero-cost cells in the approach area and passes their costs outward, updating a cell whenever it finds a cheaper way back to the goal. Around a wall, the nearby cells on the far side get their costs via a route around the wall. That gives the forward walk a way to choose which direction to go even when the pad is out of sight. The grid walk can leave many small turns, so the shortcut pass tests straight lines that would let it skip several of those turns at once.

### Saved routes

For a named map, the pilot saves the final waypoints and safety gap under the repository's `tmp/pathplans/` directory. For example, `maze` uses `tmp/pathplans/maze.json`. The desktop and headless commands reuse a matching cache by default. A cache hit skips the planning grid, and the desktop opens directly to the paused flight view. A missing, unreadable, or stale cache triggers a fresh plan. Changing the map's spawn or terrain or the lander's dimensions invalidates the cache.

Use `--no-load-cached` to run the planner again and refresh the saved route. The standalone `path-planner` command always builds and shows its grid.

## Flying the route

The runner calls `Pilot.control(state, dt)` with a flight snapshot and elapsed time. The pilot reads the inputs it needs from the snapshot and returns a `FlightAction` containing the requested throttle and angle.

1. **Steer toward the current waypoint.** On each flight step, the pilot reads the craft's position and velocity and chooses a target velocity aimed at the waypoint. The normal cruise target is 10. It uses 5 for clearance gaps under 3 pixels or after coming within 100 pixels of the final waypoint. A separate near-target branch estimates turning and deceleration distance and can select the approach velocity of 10.
2. **Turn the velocity request into thrust.** The pilot subtracts the current velocity from the target velocity to get a correction, then caps its magnitude. It treats that correction as desired acceleration, subtracts map gravity, and multiplies by the craft's mass to get the thrust request. It tries successively smaller acceleration requests to fit the thrust limits, then nudges the current thrust vector toward the result. The simulator applies the resulting throttle and angle through the lander's own rate limits.
3. **Advance through the waypoints.** When the craft comes within 6 pixels of the current waypoint, the pilot advances to the next one and reports progress in the console.
4. **Descend upright.** After the last waypoint, the pilot requests thrust at âˆ’90Â° with a magnitude equal to half the map gravity's magnitude. With the usual downward gravity, this leaves a net downward acceleration for the final descent. The [simulator engine](simulator.md) determines whether touchdown counts as a landing or a crash.

The waypoint gives the pilot a direction to travel, while the current velocity tells it what needs correcting. For example, if the next waypoint is to the right and the craft is already drifting downward, the velocity correction points up and right. The pilot also has to counter downward gravity, so it asks for a thrust vector that is tilted right and points upward. The length of that vector becomes throttle and its direction becomes the requested angle.

The near-target estimate combines how far the craft might travel while changing its thrust with an estimate based on its current speed. The pilot uses that distance to decide when to switch from its cruise target to the approach target. Once the pilot switches to its fixed upright thrust command, any remaining sideways drift can affect where the craft touches down.

