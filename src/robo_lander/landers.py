import math
import tkinter as tk

from robo_lander.misc import V
from robo_lander.paths import sprite_path


class Lander:
    MAX_THROTTLE = 20
    MIN_THROTTLE = 0
    MAX_THROTTLE_ADJUST_RATE = 10
    MAX_THROTTLE_REDUCE_RATE = 10
    MAX_ABS_ANGLE = 90
    MAX_ANGLE_CHANGE_RATE = 45
    LANDER_WIDTH = 21
    LANDER_HEIGHT = 21
    CRAFT = None
    COLLISION = None

    def __init__(self, x, y, th, fuel, lp, master=None):
        if Lander.CRAFT is None:
            image = tk.PhotoImage(master=master, file=str(sprite_path("lander.png")))
            Lander.LANDER_WIDTH = image.width()
            Lander.LANDER_HEIGHT = image.height()
            Lander.CRAFT = [
                (j, i) for i in range(image.height()) for j in range(image.width())
                if image.transparency_get(j, i) or image.get(j, i)[0] >= 17
            ]
            image = tk.PhotoImage(master=master, file=str(sprite_path("collision-lander.png")))
            Lander.COLLISION = [
                [image.transparency_get(i, j) or image.get(i, j) != (0, 0, 0)
                 for j in range(image.height())] for i in range(image.width())
            ]
        self.setPos(V(x, y))
        self.setTheta(-90, -1)
        self.setThrottle(th, -1)
        self.phy = lp
        self.phy.setFuel(fuel)

    def getCollosionTable(self):
        temp = []
        x, y = self.pos.getX(), self.pos.getY()
        w, h = self.getWidth(), self.getHeight()
        for i in range(len(self.COLLISION)):
            for j in range(len(self.COLLISION[0])):
                if self.COLLISION[i][j]:
                    xc, yc = i - (w - 1) / 2, j - (h - 1) / 2
                    sin = math.sin(math.radians(self.theta + 90))
                    cos = math.cos(math.radians(self.theta + 90))
                    xn, yn = xc * cos - yc * sin, xc * sin + yc * cos
                    temp.append(V(xn + x, yn + y))
        return temp

    def move(self, dt):
        p = self.getPos()
        force = V.createVFromPolar(self.getThrottle(), self.getTheta())
        self.setPos(p.add(self.phy.computeDPos(force, dt)))

    def setIdle(self):
        self.phy.setVel(V(0, 0))

    def setFuel(self, d):
        self.phy.setFuel(d)

    def getFuel(self):
        return self.phy.getFuel()

    def getPos(self):
        return self.pos

    def getAcc(self):
        return self.phy.getAcc()

    def getVel(self):
        return self.phy.getVel()

    def getThrottle(self):
        return self.throttle

    def setThrottle(self, throttle, dt):
        if dt == -1:
            self.throttle = throttle
        else:
            if throttle > self.throttle:
                dth = self.MAX_THROTTLE_ADJUST_RATE * dt
                if throttle - self.throttle < dth:
                    dth = throttle - self.throttle
            else:
                dth = -self.MAX_THROTTLE_REDUCE_RATE * dt
                if throttle - self.throttle > dth:
                    dth = throttle - self.throttle
            self.throttle += dth
            if self.throttle > 0:
                self.throttle = min(self.throttle, self.phy.getFuel())
            else:
                self.throttle = max(self.throttle, -self.phy.getFuel())
            if self.throttle > 0:
                self.throttle = min(self.throttle, self.MAX_THROTTLE)
            else:
                self.throttle = max(self.throttle, self.MIN_THROTTLE)

    def setTheta(self, theta, dt):
        l1, l2 = -90 + self.MAX_ABS_ANGLE, -90 - self.MAX_ABS_ANGLE
        if theta > l1:
            theta = l1
        elif theta < l2:
            theta = l2
        if dt == -1:
            self.theta = theta
        else:
            if theta > self.theta:
                dth = self.MAX_ANGLE_CHANGE_RATE * dt
            else:
                dth = -self.MAX_ANGLE_CHANGE_RATE * dt
            if abs(theta - self.theta) < abs(dth):
                self.theta = theta
            else:
                self.theta += dth

    def getTheta(self):
        return self.theta

    def getMass(self):
        return self.phy.getMass()

    def setPos(self, p):
        if p is not None:
            self.pos = p

    def draw(self, canvas, scaleX, scaleY, x, y):
        if x == -1 or y == -1:
            p = self.getPos()
            x, y = p.getIntX(), p.getIntY()
        angle = math.radians(self.getTheta() + 90)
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
        t_perc = int(20 * self.throttle / self.MAX_THROTTLE)
        for start, end in [(-1, 0), (0, 0), (1, 1), (2, 1)]:
            canvas.create_line(*transform(start, 8), *transform(end, 8 + t_perc), fill="red")

    def getWidth(self):
        return self.LANDER_WIDTH

    def getHeight(self):
        return self.LANDER_HEIGHT

    def __str__(self):
        p = self.getPos()
        return f"pos={p.getIntX()},{p.getIntY()}  th={self.getTheta()}  v({self.phy.getVel()})"
