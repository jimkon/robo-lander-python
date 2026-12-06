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
        self.resetControls(self.settings.upright_angle, initial_throttle)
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

    def step(self, dt):
        """Apply the active controls and advance physics by dt seconds."""
        self._advanceThrottle(dt)
        if self._theta_rate is None:
            limit = self.settings.max_angle_change_rate * dt
            change = self._target_theta - self.theta
            self.theta += min(limit, max(-limit, change))
        else:
            self.theta = self._clampTheta(self.theta + self._theta_rate * dt)
        self.move(dt)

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

    def setThrottle(self, throttle):
        self._target_throttle = throttle

    def _advanceThrottle(self, dt):
        change = self._target_throttle - self.throttle
        if change > 0:
            self.throttle += min(change, self.settings.max_throttle_adjust_rate * dt)
        else:
            self.throttle += max(change, -self.settings.max_throttle_reduce_rate * dt)
        fuel = self.physics.getFuel()
        if self.throttle > 0:
            self.throttle = min(self.throttle, fuel)
        else:
            self.throttle = max(self.throttle, -fuel)
        if self.throttle > 0:
            self.throttle = min(self.throttle, self.settings.max_throttle)
        else:
            self.throttle = max(self.throttle, self.settings.min_throttle)

    def _clampTheta(self, theta):
        upright = self.settings.upright_angle
        limit = self.settings.max_abs_angle
        return min(upright + limit, max(upright - limit, theta))

    def setTheta(self, theta):
        """Store a target angle in degrees and switch to target control."""
        self._target_theta = self._clampTheta(theta)
        self._theta_rate = None

    def setThetaRate(self, rate):
        """Store a turn rate in degrees per second and switch to rate control."""
        limit = self.settings.max_angle_change_rate
        self._theta_rate = min(limit, max(-limit, rate))

    def resetControls(self, theta, throttle):
        """Set the initial angle and throttle and replace any pending commands."""
        self.setTheta(theta)
        self.setThrottle(throttle)
        self.theta = self._target_theta
        self.throttle = self._target_throttle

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

