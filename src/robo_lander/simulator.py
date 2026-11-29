import json
import math
import time
import tkinter as tk
from concurrent.futures import Future
from queue import Empty, SimpleQueue
from threading import Thread

from .legacy_map import JAVA_MAP_HEADER, read_java_map

from .misc import Line, V, java_divide
from .paths import map_path, sprite_path


class LanderPhysics:
    fuelMass = 0

    def __init__(self, m, vel0, g):
        self.vehMass = 1
        self.fuel = 0
        self.mass = m
        self.vel = vel0
        self.g = g
        self.acc = V(0, 0)
        self.dt = 0

    def getAcc(self):
        return self.acc

    def getFuel(self):
        return self.fuel

    def setFuel(self, fuel):
        self.fuel = fuel

    def setFuelMass(self, d):
        LanderPhysics.fuelMass = d

    def computeDPos(self, throttleForce, dt):
        if dt == 0:
            return V(0, 0)
        self.mass = self.vehMass + self.fuel * self.fuelMass
        self.acc = self.g.add(throttleForce.mult(java_divide(1, self.mass)))
        dv = self.acc.mult(dt)
        self.vel = self.vel.add(dv)
        fuelconsumption = throttleForce.getDistance() * dt
        self.fuel -= fuelconsumption
        return self.vel.mult(dt)

    def getMass(self):
        return self.mass

    def setMass(self, mass):
        self.mass = mass

    def getVel(self):
        return self.vel

    def setVel(self, vel):
        self.vel = vel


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


class Map:
    def __init__(self, lines=(), g=None, sx=0, sy=0):
        self.lines = []
        self.g = g
        self.starting_x, self.starting_y = sx, sy
        self.minx = self.maxx = self.miny = self.maxy = 0
        self.closestLineSegment = None
        for line in lines:
            self.addLine(line)

    def checkIfClosestLineIsHorizontal(self):
        p1, p2 = self.closestLineSegment.getPoints()
        return p1.getIntY() == p2.getIntY()

    @staticmethod
    def load(path):
        raw = map_path(path).read_bytes()
        data = read_java_map(raw) if raw.startswith(JAVA_MAP_HEADER) else json.loads(raw)
        lines = []
        for entry in data["lines"]:
            line = Line(V(*point) for point in entry["points"])
            line.setPrintDistances(entry["printDistances"])
            lines.append(line)
        return Map(lines, V(*data["gravity"]), *data["start"])

    def save(self, path):
        data = {
            "gravity": [self.g.getX(), self.g.getY()],
            "start": [self.starting_x, self.starting_y],
            "lines": [
                {"points": [[p.getX(), p.getY()] for p in line.getPoints()],
                 "printDistances": line.printDistances}
                for line in self.lines
            ],
        }
        with open(path, "w", encoding="utf-8") as stream:
            json.dump(data, stream, indent=2)

    def getLines(self):
        return self.lines.copy()

    def getLandingBase(self):
        for line in self.lines:
            p = line.getPoints()
            for i in range(len(p) - 1):
                if p[i].getIntY() == p[i + 1].getIntY():
                    return Line(p[i], p[i + 1])
        return None

    def getG(self):
        return self.g

    def setG(self, g):
        self.g = g

    def getStarting_x(self):
        return self.starting_x

    def setStarting_x(self, starting_x):
        self.starting_x = starting_x

    def getStarting_y(self):
        return self.starting_y

    def setStarting_y(self, starting_y):
        self.starting_y = starting_y

    def setPrintDistances(self, printDistances):
        for line in self.lines:
            line.setPrintDistances(printDistances)

    def addLine(self, *points):
        line = points[0] if len(points) == 1 and isinstance(points[0], Line) else Line(*points)
        self.lines.append(line)
        if line.getMaxx() > self.maxx:
            self.maxx = line.getMaxx()
        if line.getMaxy() > self.maxy:
            self.maxy = line.getMaxy()
        if line.getMinx() > self.minx:
            self.minx = line.getMinx()
        if line.getMiny() > self.miny:
            self.miny = line.getMiny()

    def draw(self, canvas, scaleX, scaleY, x, y):
        if self.closestLineSegment is not None:
            p1, p2 = self.closestLineSegment.getPoints()
            canvas.create_line(p1.getIntX(), p1.getIntY(), p2.getIntX(), p2.getIntY(), fill="red")

    def getWidth(self):
        return self.maxx - self.minx

    def getHeight(self):
        return self.maxy - self.miny

    def checkCollision(self, collisionTable):
        d = -1
        for line in self.lines:
            line.computeDistances(collisionTable)
            if line.getMinDistance() < d or d == -1:
                d = line.getMinDistance()
                self.closestLineSegment = line.getClosestLineSegmentToLander()
            if line.checkForDistanceEqualsToZero():
                return True
        return False


class Player:
    def __init__(self, lref, mref, monref):
        self.throttle, self.theta = 0, -90
        self.lander, self.map, self.monitor = lref, mref, monref

    def control(self, dt):
        raise NotImplementedError

    def getThrottle(self):
        return self.throttle

    def getTheta(self):
        return self.theta

    def printConsoleMessage(self, s):
        self.monitor.printConsoleMessage(s)

    def printErrorMessage(self, s):
        self.monitor.printErrorMessage(s)


class Simulator:
    def __init__(self, m, root):
        from .gui import Monitor
        from .player import Pilot

        self.map = m
        self.dt = 0
        self.paused = True
        self.keys = [False] * 256
        self.lander = Lander(m.getStarting_x(), m.getStarting_y(), m.getG().getY(),
                             1000000, LanderPhysics(1, V(0, 0), m.getG()), root)
        m.checkCollision(self.lander.getCollosionTable())
        self.monitor = Monitor(root, self.lander, m)
        root.bind("<KeyPress>", self.keyPressed)
        root.bind("<KeyRelease>", self.keyReleased)
        root.focus_set()
        self.monitor.updateInfo(self.lander.getThrottle(), self.lander.getTheta())
        self.player = None
        root.title(Monitor.TITLE + "  PLANNING ROUTE")
        messages = SimpleQueue()
        planned = Future()

        def plan_route():
            try:
                player = Pilot(self.lander, m, self.monitor, messages.put)
            except Exception as exc:
                planned.set_exception(exc)
            else:
                planned.set_result(player)

        Thread(target=plan_route, daemon=True).start()
        root.after(50, self.finishPlanning, messages, planned)

    def finishPlanning(self, messages, planned):
        done = planned.done()
        while True:
            try:
                message = messages.get_nowait()
            except Empty:
                break
            self.monitor.printConsoleMessage(message)
        root = self.monitor.root
        if not done:
            root.after(50, self.finishPlanning, messages, planned)
            return
        try:
            self.player = planned.result()
        except Exception as exc:
            root.title(self.monitor.TITLE + "  ROUTE PLANNING FAILED")
            self.monitor.printConsoleMessage("Route planning failed. See Errors for details.")
            self.monitor.printErrorMessage(f"{type(exc).__name__}: {exc}")
            return
        self.plannerWindow = self.player.pp.showMap(root)
        root.title(self.monitor.TITLE + "  PAUSED")
        self.monitor.printConsoleMessage("Press R to start the simulation.")
        root.after_idle(root.lift)
        root.after_idle(root.focus_set)
        self.startSimulation()

    def startSimulation(self):
        self.lastTime = time.monotonic_ns() // 1_000_000
        self.monitor.root.after(0, self.step)

    def step(self):
        now = time.monotonic_ns() // 1_000_000
        self.dt = (now - self.lastTime) / 1000
        self.lastTime = now
        if not self.paused:
            self.player.control(self.dt)
            self.lander.setThrottle(self.player.getThrottle(), self.dt)
            self.lander.setTheta(self.player.getTheta(), self.dt)
            self.lander.move(self.dt)
            self.monitor.updateInfo(self.lander.getThrottle(), self.lander.getTheta())
            if self.map.checkCollision(self.lander.getCollosionTable()):
                if (-94 < self.lander.getTheta() < -86
                        and self.lander.getVel().getDistance() < 20
                        and self.map.checkIfClosestLineIsHorizontal()):
                    self.monitor.printConsoleMessage("YOU LANDED SUCCESFULLY")
                else:
                    self.monitor.printConsoleMessage("YOU CRASHED")
                self.paused = True
        self.monitor.root.after(10 if not self.paused else 1, self.step)

    def keyAction(self):
        if self.keys[ord("w")]:
            self.lander.setThrottle(100, self.dt)
        elif self.keys[ord("s")]:
            self.lander.setThrottle(-100, self.dt)
        else:
            self.lander.setThrottle(0, self.dt)
        if self.keys[ord("a")]:
            self.lander.setTheta(-180, self.dt)
        elif self.keys[ord("d")]:
            self.lander.setTheta(0, self.dt)
        else:
            self.lander.setTheta(self.lander.getTheta(), self.dt)

    def keyPressed(self, event):
        if self.player is None:
            return
        key = event.char.lower()
        if len(key) == 1 and ord(key) < len(self.keys):
            self.keys[ord(key)] = True
        if self.keys[ord("p")] and not self.paused:
            self.monitor.root.title(self.monitor.TITLE + "  PAUSED")
            self.monitor.printConsoleMessage("PAUSE")
            self.paused = True
        if self.keys[ord("r")] and self.paused:
            self.monitor.printConsoleMessage("UNPAUSE")
            self.monitor.root.title(self.monitor.TITLE)
            self.lastTime = time.monotonic_ns() // 1_000_000
            self.paused = False
        if self.keys[ord("n")]:
            self.lander.setPos(V(self.map.getStarting_x(), self.map.getStarting_y()))
            self.lander.setTheta(-90, -1)
            self.lander.setFuel(100000)
            self.lander.setIdle()
            self.lander.setThrottle(0, -1)
            self.map.checkCollision(self.lander.getCollosionTable())
            self.monitor.root.title(self.monitor.TITLE + "  PAUSED")
            self.paused = True

    def keyReleased(self, event):
        key = event.char.lower()
        if len(key) == 1 and ord(key) < len(self.keys):
            self.keys[ord(key)] = False
