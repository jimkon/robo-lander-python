import argparse
from pathlib import Path


def main(argv=None):
    from .simulation.simulator import DEFAULT_MAX_STEPS, DEFAULT_STEP_SECONDS, HeadlessSimulator, TkSimulator

    parser = argparse.ArgumentParser(description="Robo Lander Simulator")
    commands = parser.add_subparsers(dest="command", required=True)
    simulate = commands.add_parser("simulate", help="run the simulator and autopilot")
    simulate.add_argument("map", nargs="?", default="maze2", help="map name or path (default: maze2)")
    headless = commands.add_parser("simulate-headless", help="fly the map and record a timeline")
    headless.add_argument("map", nargs="?", default="maze2", help="map name or path (default: maze2)")
    headless.add_argument("--dt", type=float, default=DEFAULT_STEP_SECONDS, help="seconds per step (default: %(default)s)")
    headless.add_argument("--max-steps", type=int, default=DEFAULT_MAX_STEPS, help="step limit (default: %(default)s)")
    for command in (simulate, headless):
        command.add_argument("-o", "--output", type=Path,
                             help="timeline path (default: tmp/timelines/<map>_temp.json)")
        command.add_argument("--load-cached", action=argparse.BooleanOptionalAction, default=True,
                             help="reuse a saved route when available (enabled by default)")
    replay = commands.add_parser("replay-html", help="build a self-contained browser replay from a timeline")
    replay.add_argument("timeline", type=Path, help="timeline JSON or JSONL")
    replay.add_argument("-m", "--map", dest="map_path", type=Path,
                        help="map JSON (default: maps/<timeline-name-prefix>.json)")
    replay.add_argument("-o", "--output", type=Path, help="HTML output (default: <timeline-stem>_replay.html)")
    commands.add_parser("map-maker", help="open the map editor")
    planner = commands.add_parser("path-planner", help="show the planned path")
    planner.add_argument("map", help="map name or path")
    args = parser.parse_args(argv)

    from robo_lander.maps.model import Map

    if args.command == "replay-html":
        from .simulation.replay import build_replay_html
        try:
            output = build_replay_html(args.timeline, args.map_path, args.output)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            parser.error(f"could not build replay: {exc}")
        print(f"Replay saved to {output}")
        return

    if args.command != "map-maker":
        try:
            loaded_map = Map.load(args.map)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            parser.error(f"could not load map {args.map}: {exc}")

    if args.command == "simulate-headless":
        try:
            simulator = HeadlessSimulator(loaded_map, dt=args.dt, max_steps=args.max_steps,
                                          load_cached=args.load_cached, output_path=args.output)
            outcome = simulator.run()
        except (OSError, ValueError, RuntimeError, IndexError) as exc:
            parser.error(str(exc))
        print(f"Flight ended: {outcome}. Timeline saved to {simulator.timeline_logger.output_path}")
        return

    from .ui.gui import DisplayImage, create_root, run_tk_simulation
    from .settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings

    if args.command == "path-planner":
        from .solutions.player import PathPlanner

        path_planner = PathPlanner(loaded_map, lander_settings=LanderSettings.from_toml())
        print("initializing map")
        path_planner.initMap()
        print("computing field")
        path_planner.computeDistanceField()
        try:
            print("computing path")
            path_planner.computePath()
            print("drawing path")
            print("optimizing map")
            path_planner.optimizePath()
        except (RuntimeError, IndexError):
            pass
        print("done")
        window = DisplayImage(path_planner.minimap)
        window.f.mainloop()
    elif args.command == "map-maker":
        from .ui.map_maker import MapMaker

        root = create_root()
        MapMaker(root)
        root.mainloop()
    else:
        try:
            simulator = TkSimulator(
                loaded_map,
                run_ui=run_tk_simulation,
                settings=SimulatorSettings.from_toml(),
                lander_settings=LanderSettings.from_toml(),
                physics_settings=LanderPhysicsSettings.from_toml(),
                load_cached=args.load_cached,
                output_path=args.output,
            )
            simulator.run()
        except (OSError, ValueError) as exc:
            parser.error(str(exc))


