import math
from collections.abc import Iterable

from robo_lander.utils.geometry import V
from robo_lander.settings import LanderSettings


class Lander:
    def __init__(self, x, y, initial_throttle, fuel, physics, *,
                 collision_pixels: Iterable[tuple[int, int]],
                 settings: LanderSettings | None = None):
        """Create a lander with collision pixels measured from the sprite's top left."""
        self.settings = settings if settings is not None else LanderSettings.from_toml()
        self.collision_pixels = tuple(collision_pixels)
        self.setPosition(V(x, y))
        self.setTheta(self.settings.upright_angle, self.settings.apply_immediately)
        self.setThrottle(initial_throttle, self.settings.apply_immediately)
        self.physics = physics
        self.physics.setFuel(fuel)

    def getCollisionPoints(self):
        collision_points = []
        x, y = self.pos.getX(), self.pos.getY()
        width, height = self.getWidth(), self.getHeight()
        angle = math.radians(self.theta - self.settings.upright_angle)
        sin, cos = math.sin(angle), math.cos(angle)
        for pixel_x, pixel_y in self.collision_pixels:
            centered_x, centered_y = pixel_x - (width - 1) / 2, pixel_y - (height - 1) / 2
            rotated_x, rotated_y = centered_x * cos - centered_y * sin, centered_x * sin + centered_y * cos
            collision_points.append(V(rotated_x + x, rotated_y + y))
        return collision_points

    def move(self, dt):
        position = self.getPosition()
        force = V.createVFromPolar(self.getThrottle(), self.getTheta())
        self.setPosition(position.add(self.physics.computeDisplacement(force, dt)))

    def setIdle(self):
        self.physics.setVelocity(V(0, 0))

    def setFuel(self, fuel):
        self.physics.setFuel(fuel)

    def getFuel(self):
        return self.physics.getFuel()

    def getPosition(self):
        return self.pos

    def getAcceleration(self):
        return self.physics.getAcceleration()

    def getVelocity(self):
        return self.physics.getVelocity()

    def getThrottle(self):
        return self.throttle

    def setThrottle(self, throttle, dt):
        if dt == self.settings.apply_immediately:
            self.throttle = throttle
        else:
            if throttle > self.throttle:
                throttle_change = self.settings.max_throttle_adjust_rate * dt
                if throttle - self.throttle < throttle_change:
                    throttle_change = throttle - self.throttle
            else:
                throttle_change = -self.settings.max_throttle_reduce_rate * dt
                if throttle - self.throttle > throttle_change:
                    throttle_change = throttle - self.throttle
            self.throttle += throttle_change
            if self.throttle > 0:
                self.throttle = min(self.throttle, self.physics.getFuel())
            else:
                self.throttle = max(self.throttle, -self.physics.getFuel())
            if self.throttle > 0:
                self.throttle = min(self.throttle, self.settings.max_throttle)
            else:
                self.throttle = max(self.throttle, self.settings.min_throttle)

    def setTheta(self, theta, dt):
        maximum_angle, minimum_angle = self.settings.upright_angle + self.settings.max_abs_angle, self.settings.upright_angle - self.settings.max_abs_angle
        if theta > maximum_angle:
            theta = maximum_angle
        elif theta < minimum_angle:
            theta = minimum_angle
        if dt == self.settings.apply_immediately:
            self.theta = theta
        else:
            if theta > self.theta:
                angle_change = self.settings.max_angle_change_rate * dt
            else:
                angle_change = -self.settings.max_angle_change_rate * dt
            if abs(theta - self.theta) < abs(angle_change):
                self.theta = theta
            else:
                self.theta += angle_change

    def getTheta(self):
        return self.theta

    def getMass(self):
        return self.physics.getMass()

    def setPosition(self, position):
        if position is not None:
            self.pos = position

    def getWidth(self):
        return self.settings.lander_width

    def getHeight(self):
        return self.settings.lander_height

    def __str__(self):
        position = self.getPosition()
        return f"pos={position.getIntX()},{position.getIntY()}  initial_throttle={self.getTheta()}  v({self.physics.getVelocity()})"

