import math
import tkinter as tk

from robo_lander.constants import DRAW_AT_WORLD_POSITION
from robo_lander.misc import V
from robo_lander.paths import sprite_path
from robo_lander.settings import LanderSettings


class Lander:
    def __init__(self, x, y, initial_throttle, fuel, physics, master=None, *,
                 settings: LanderSettings | None = None):
        self.settings = settings if settings is not None else LanderSettings.from_toml()

        image = tk.PhotoImage(master=master, file=str(sprite_path("lander.png")))
        self.craft_pixels = [
            (j, i) for i in range(image.height()) for j in range(image.width())
            if image.transparency_get(j, i) or image.get(j, i)[0] >= self.settings.sprite_red_threshold
        ]
        image = tk.PhotoImage(master=master, file=str(sprite_path("collision-lander.png")))
        self.collision_mask = [
            [image.transparency_get(i, j) or image.get(i, j) != self.settings.collision_background_rgb
             for j in range(image.height())] for i in range(image.width())
        ]
        self.setPosition(V(x, y))
        self.setTheta(self.settings.upright_angle, self.settings.apply_immediately)
        self.setThrottle(initial_throttle, self.settings.apply_immediately)
        self.physics = physics
        self.physics.setFuel(fuel)

    def getCollisionPoints(self):
        collision_points = []
        x, y = self.pos.getX(), self.pos.getY()
        width, height = self.getWidth(), self.getHeight()
        for i in range(len(self.collision_mask)):
            for j in range(len(self.collision_mask[0])):
                if self.collision_mask[i][j]:
                    centered_x, centered_y = i - (width - 1) / 2, j - (height - 1) / 2
                    sin = math.sin(math.radians(self.theta - self.settings.upright_angle))
                    cos = math.cos(math.radians(self.theta - self.settings.upright_angle))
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

    def draw(self, canvas, scaleX, scaleY, x, y):
        if x == DRAW_AT_WORLD_POSITION or y == DRAW_AT_WORLD_POSITION:
            position = self.getPosition()
            x, y = position.getIntX(), position.getIntY()
        angle = math.radians(self.getTheta() - self.settings.upright_angle)
        sin, cos = math.sin(angle), math.cos(angle)

        def transform(px, py):
            dx, dy = px * scaleX, py * scaleY
            return x + dx * cos - dy * sin, y + dx * sin + dy * cos

        for j, i in self.craft_pixels:
            px = j - (self.getWidth() - 1) // 2
            py = i - (self.getHeight() - 1) // 2
            corners = (transform(px, py), transform(px + 1, py),
                       transform(px + 1, py + 1), transform(px, py + 1))
            canvas.create_polygon(*(value for corner in corners for value in corner),
                                  fill="white")
        flame_length = int(self.settings.max_flame_length * self.throttle / self.settings.max_throttle)
        for start, end in self.settings.flame_strokes:
            canvas.create_line(*transform(start, self.settings.flame_origin_y),
                               *transform(end, self.settings.flame_origin_y + flame_length), fill="red")

    def getWidth(self):
        return self.settings.lander_width

    def getHeight(self):
        return self.settings.lander_height

    def __str__(self):
        position = self.getPosition()
        return f"pos={position.getIntX()},{position.getIntY()}  initial_throttle={self.getTheta()}  v({self.physics.getVelocity()})"
