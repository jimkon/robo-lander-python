import math
import tkinter as tk

from robo_lander.constants import DRAW_AT_WORLD_POSITION
from robo_lander.misc import V
from robo_lander.paths import sprite_path
from robo_lander.settings import get_settings


_LANDER_SETTINGS = get_settings()["lander"]


class Lander:
    MAX_THROTTLE = _LANDER_SETTINGS["MAX_THROTTLE"]
    MIN_THROTTLE = _LANDER_SETTINGS["MIN_THROTTLE"]
    MAX_THROTTLE_ADJUST_RATE = _LANDER_SETTINGS["MAX_THROTTLE_ADJUST_RATE"]
    MAX_THROTTLE_REDUCE_RATE = _LANDER_SETTINGS["MAX_THROTTLE_REDUCE_RATE"]
    UPRIGHT_ANGLE = _LANDER_SETTINGS["UPRIGHT_ANGLE"]
    APPLY_IMMEDIATELY = _LANDER_SETTINGS["APPLY_IMMEDIATELY"]
    SPRITE_RED_THRESHOLD = _LANDER_SETTINGS["SPRITE_RED_THRESHOLD"]
    COLLISION_BACKGROUND_RGB = tuple(_LANDER_SETTINGS["COLLISION_BACKGROUND_RGB"])
    MAX_FLAME_LENGTH = _LANDER_SETTINGS["MAX_FLAME_LENGTH"]
    FLAME_ORIGIN_Y = _LANDER_SETTINGS["FLAME_ORIGIN_Y"]
    FLAME_STROKES = tuple(tuple(stroke) for stroke in _LANDER_SETTINGS["FLAME_STROKES"])
    MAX_ABS_ANGLE = _LANDER_SETTINGS["MAX_ABS_ANGLE"]
    MAX_ANGLE_CHANGE_RATE = _LANDER_SETTINGS["MAX_ANGLE_CHANGE_RATE"]
    LANDER_WIDTH = _LANDER_SETTINGS["LANDER_WIDTH"]
    LANDER_HEIGHT = _LANDER_SETTINGS["LANDER_HEIGHT"]
    CRAFT = None
    COLLISION = None

    def __init__(self, x, y, initial_throttle, fuel, physics, master=None):
        if Lander.CRAFT is None:
            image = tk.PhotoImage(master=master, file=str(sprite_path("lander.png")))
            Lander.CRAFT = [
                (j, i) for i in range(image.height()) for j in range(image.width())
                if image.transparency_get(j, i) or image.get(j, i)[0] >= self.SPRITE_RED_THRESHOLD
            ]
            image = tk.PhotoImage(master=master, file=str(sprite_path("collision-lander.png")))
            Lander.COLLISION = [
                [image.transparency_get(i, j) or image.get(i, j) != self.COLLISION_BACKGROUND_RGB
                 for j in range(image.height())] for i in range(image.width())
            ]
        self.setPosition(V(x, y))
        self.setTheta(self.UPRIGHT_ANGLE, self.APPLY_IMMEDIATELY)
        self.setThrottle(initial_throttle, self.APPLY_IMMEDIATELY)
        self.physics = physics
        self.physics.setFuel(fuel)

    def getCollisionPoints(self):
        collision_points = []
        x, y = self.pos.getX(), self.pos.getY()
        width, height = self.getWidth(), self.getHeight()
        for i in range(len(self.COLLISION)):
            for j in range(len(self.COLLISION[0])):
                if self.COLLISION[i][j]:
                    centered_x, centered_y = i - (width - 1) / 2, j - (height - 1) / 2
                    sin = math.sin(math.radians(self.theta - self.UPRIGHT_ANGLE))
                    cos = math.cos(math.radians(self.theta - self.UPRIGHT_ANGLE))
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
        if dt == self.APPLY_IMMEDIATELY:
            self.throttle = throttle
        else:
            if throttle > self.throttle:
                throttle_change = self.MAX_THROTTLE_ADJUST_RATE * dt
                if throttle - self.throttle < throttle_change:
                    throttle_change = throttle - self.throttle
            else:
                throttle_change = -self.MAX_THROTTLE_REDUCE_RATE * dt
                if throttle - self.throttle > throttle_change:
                    throttle_change = throttle - self.throttle
            self.throttle += throttle_change
            if self.throttle > 0:
                self.throttle = min(self.throttle, self.physics.getFuel())
            else:
                self.throttle = max(self.throttle, -self.physics.getFuel())
            if self.throttle > 0:
                self.throttle = min(self.throttle, self.MAX_THROTTLE)
            else:
                self.throttle = max(self.throttle, self.MIN_THROTTLE)

    def setTheta(self, theta, dt):
        maximum_angle, minimum_angle = self.UPRIGHT_ANGLE + self.MAX_ABS_ANGLE, self.UPRIGHT_ANGLE - self.MAX_ABS_ANGLE
        if theta > maximum_angle:
            theta = maximum_angle
        elif theta < minimum_angle:
            theta = minimum_angle
        if dt == self.APPLY_IMMEDIATELY:
            self.theta = theta
        else:
            if theta > self.theta:
                angle_change = self.MAX_ANGLE_CHANGE_RATE * dt
            else:
                angle_change = -self.MAX_ANGLE_CHANGE_RATE * dt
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
        angle = math.radians(self.getTheta() - self.UPRIGHT_ANGLE)
        sin, cos = math.sin(angle), math.cos(angle)

        def transform(px, py):
            dx, dy = px * scaleX, py * scaleY
            return x + dx * cos - dy * sin, y + dx * sin + dy * cos

        for j, i in self.CRAFT:
            px = j - (self.getWidth() - 1) // 2
            py = i - (self.getHeight() - 1) // 2
            corners = (transform(px, py), transform(px + 1, py),
                       transform(px + 1, py + 1), transform(px, py + 1))
            canvas.create_polygon(*(value for corner in corners for value in corner),
                                  fill="white")
        flame_length = int(self.MAX_FLAME_LENGTH * self.throttle / self.MAX_THROTTLE)
        for start, end in self.FLAME_STROKES:
            canvas.create_line(*transform(start, self.FLAME_ORIGIN_Y),
                               *transform(end, self.FLAME_ORIGIN_Y + flame_length), fill="red")

    def getWidth(self):
        return self.LANDER_WIDTH

    def getHeight(self):
        return self.LANDER_HEIGHT

    def __str__(self):
        position = self.getPosition()
        return f"pos={position.getIntX()},{position.getIntY()}  initial_throttle={self.getTheta()}  v({self.physics.getVelocity()})"
