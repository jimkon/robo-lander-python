import argparse


def main():
    parser = argparse.ArgumentParser(description="Robo Lander Simulator")
    commands = parser.add_subparsers(dest="command", required=True)
    simulate = commands.add_parser("simulate", help="run the simulator and autopilot")
    simulate.add_argument("map", nargs="?", default="maze2", help="map name or path (default: maze2)")
    commands.add_parser("map-maker", help="open the map editor")
    planner = commands.add_parser("path-planner", help="show the planned path")
    planner.add_argument("map", help="map name or path")
    args = parser.parse_args()

    from .gui import create_root
    from .settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings
    from .simulator import Simulator
    from robo_lander.maps import Map

    if args.command != "map-maker":
        try:
            loaded_map = Map.load(args.map)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            parser.error(f"could not load map {args.map}: {exc}")

    if args.command == "path-planner":
        from .player import PathPlanner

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
        window = path_planner.showMap()
        window.f.mainloop()
    else:
        root = create_root()
        if args.command == "map-maker":
            from .map_maker import MapMaker

            MapMaker(root)
        else:
            Simulator(
                loaded_map,
                root,
                settings=SimulatorSettings.from_toml(),
                lander_settings=LanderSettings.from_toml(),
                physics_settings=LanderPhysicsSettings.from_toml(),
            )
        root.mainloop()
