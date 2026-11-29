from robo_lander import maps, physics, landers


class Engine:
    def __init__(
            self,
            map: maps.Map,
            physics: physics.Physics,
            lander: landers.Lander,
    ):
        self.map = map
        self.physics = physics
        self.lander = lander


