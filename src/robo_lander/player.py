from .misc import V, java_divide
from .simulator import Player
from .landers import Lander


class AverageDT:
    def __init__(self, n):
        self.maxSize = n
        self.storage = []

    def add(self, d):
        self.storage.append(d)
        if len(self.storage) > self.maxSize:
            del self.storage[0]

    def getAverage(self):
        total = 0
        for d in self.storage:
            total += d
        return java_divide(total, len(self.storage))


class PathPlanner:
    OBSTACLE = -65536  # Signed Java 0xffff0000.
    GOAL = 0
    PATH = 0x00FFFF00
    UNDEFINED = -1
    SAFETY_GAP = 0
    WIDTH, HEIGHT = 700, 500

    def __init__(self, m):
        self.map = m
        self.sx, self.sy = m.getStarting_x(), m.getStarting_y()
        base = m.getLandingBase()
        if base is None:
            raise RuntimeError("Map has no Landing base")
        p1, p2 = base.getPoints()
        self.ex = int((p1.getIntX() + p2.getIntX()) / 2)
        self.ey = p1.getIntY()
        self.minimap = [[self.UNDEFINED] * self.HEIGHT for _ in range(self.WIDTH)]
        self.path = [V(self.sx, self.sy)]
        self.pathPoints = None

    def cell(self, x, y):
        if not (0 <= x < self.WIDTH and 0 <= y < self.HEIGHT):
            raise IndexError((x, y))
        return self.minimap[x][y]

    def computeField2(self):
        x1, y1 = self.ex, self.ey - Lander.LANDER_HEIGHT // 2 - self.SAFETY_GAP
        self.cell(x1, y1)
        self.minimap[x1][y1] = 0
        points1, points2 = [], []
        while self.cell(x1, y1) == self.GOAL:
            points1.append(V(x1, y1))
            x1 += 1
        x1 = self.ex - 1
        while self.cell(x1, y1) == self.GOAL:
            points1.append(V(x1, y1))
            x1 -= 1
        v = ((1.414, 1, 1.414), (1, 0, 1), (1.414, 1, 1.414))
        while points1:
            for p in points1:
                x, y = p.getIntX(), p.getIntY()
                for i in range(-1, 2):
                    for j in range(-1, 2):
                        if i == 0 and j == 0:
                            continue
                        try:
                            neighbor = self.cell(x + i, y + j)
                        except IndexError:
                            continue
                        distance = self.minimap[x][y] + v[i + 1][j + 1]
                        if neighbor == self.UNDEFINED or neighbor > distance:
                            self.minimap[x + i][y + j] = distance
                            points2.append(V(x + i, y + j))
            points1, points2 = points2, []
        for j in range(self.HEIGHT):
            for i in range(self.WIDTH):
                if self.minimap[i][j] not in (self.OBSTACLE, self.UNDEFINED):
                    self.minimap[i][j] *= 10

    def getPathPoints(self):
        return self.pathPoints.copy()

    def optimizePath(self):
        self.pathPoints = [self.path[0]]
        i0 = 0
        while i0 != len(self.path) - 1:
            p0 = self.path[i0]
            temp = i0 + 1
            for i in range(i0 + 1, len(self.path)):
                p1 = self.path[i]
                ps = V.getLinePoints(p0, p1)
                flag = False
                for p in ps:
                    if self.cell(p.getIntX(), p.getIntY()) == self.OBSTACLE:
                        flag = True
                        break
                if not flag:
                    temp = i
            self.pathPoints.append(self.path[temp])
            i0 = temp
        for i in range(len(self.pathPoints) - 1):
            v, v2 = self.pathPoints[i], self.pathPoints[i + 1]
            x, y = v.getIntX(), v.getIntY()
            for px, py in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                self.cell(px, py)
                self.minimap[px][py] = 0x0000FF00
            ps = V.getLinePoints(v, v2)
            for t in ps:
                self.minimap[t.getIntX()][t.getIntY()] = 0x000FF0F0

    def showMap(self, master=None):
        from .gui import DisplayImage

        return DisplayImage(self.minimap, master)

    def initMap(self):
        lines = self.map.getLines()
        half_w = Lander.LANDER_WIDTH // 2
        half_h = Lander.LANDER_HEIGHT // 2
        for line in lines:
            points = line.getPoints()
            for i in range(len(points) - 1):
                p1, p2 = points[i], points[i + 1]
                ps = V.getLinePoints(p1, p2)
                for t in ps:
                    for w in range(-half_w - self.SAFETY_GAP, half_w + self.SAFETY_GAP + 1):
                        for h in range(-half_h - self.SAFETY_GAP, half_h + self.SAFETY_GAP + 1):
                            t2 = V(w, h)
                            if t2.getDistance() <= half_h + self.SAFETY_GAP:
                                x, y = t.getIntX() + w, t.getIntY() + h
                                if 0 <= x < self.WIDTH and 0 <= y < self.HEIGHT:
                                    self.minimap[x][y] = self.OBSTACLE
        for line in lines:
            points = line.getPoints()
            for i in range(len(points) - 1):
                p1, p2 = points[i], points[i + 1]
                ps = V.getLinePoints(p1, p2)
                for t in ps:
                    x, y = t.getIntX(), t.getIntY()
                    self.minimap[x][y] = -self.cell(x, y)
        land = self.map.getLandingBase()
        p1, p2 = land.getPoints()
        ps = V.getLinePoints(p1, p2)
        for t in ps:
            if not (ps[0].getIntX() + Lander.LANDER_WIDTH < t.getIntX()
                    < ps[-1].getIntX() - Lander.LANDER_WIDTH):
                continue
            for w in range(-half_w, half_w + 1):
                for h in range(-half_h - self.SAFETY_GAP, 1):
                    x, y = t.getIntX() + w, t.getIntY() + h
                    if 0 <= x < self.WIDTH and 0 <= y < self.HEIGHT:
                        self.minimap[x][y] = self.GOAL

    def computePath(self):
        x, y = self.sx, self.sy
        while self.cell(x, y) != 0:
            if self.minimap[x][y] in (self.OBSTACLE, self.UNDEFINED):
                raise RuntimeError("There is not enough space for lander to reach the base")
            v = []
            for px, py in ((x, y - 1), (x + 1, y), (x, y + 1), (x - 1, y)):
                try:
                    v.append(self.cell(px, py))
                except IndexError:
                    v.append(self.OBSTACLE)
            minimum = self.minimap[x][y] + 101
            s = -1
            for k in range(4):
                if v[k] == self.OBSTACLE:
                    continue
                if v[k] < minimum:
                    minimum = v[k]
                    s = k
            if s == 0:
                y -= 1
            elif s == 1:
                x += 1
            elif s == 2:
                y += 1
            elif s == 3:
                x -= 1
            if self.cell(x, y) == 0:
                return
            self.path.append(V(x, y))

    def drawPath(self):
        for v in self.path:
            self.minimap[v.getIntX()][v.getIntY()] = self.PATH


class Pilot(Player):
    MAX_SAFETY_GAP = 20

    def __init__(self, lref, mref, monitor_ref, report):
        super().__init__(lref, mref, monitor_ref)
        self.moving_speed = 10
        self.c = 0
        self.k = 0
        report("Initializing pilot...")
        self.adt = AverageDT(30)
        report("Initializing path planner...")
        report("Path planner: init map, finding max safety gap")
        while True:
            self.pp = PathPlanner(mref)
            report(
                f"Path planner: trying safety gap->{PathPlanner.SAFETY_GAP}    Please wait..."
            )
            self.pp.initMap()
            self.pp.computeField2()
            try:
                self.pp.computePath()
                self.pp.drawPath()
                self.pp.optimizePath()
                PathPlanner.SAFETY_GAP += 1
            except (RuntimeError, IndexError):
                report(f"Path planner: safety gap->{PathPlanner.SAFETY_GAP}  failed ")
                break
            if PathPlanner.SAFETY_GAP > self.MAX_SAFETY_GAP:
                break
        PathPlanner.SAFETY_GAP -= 1
        self.pp = PathPlanner(mref)
        self.pp.initMap()
        report("Path planner: computing field")
        self.pp.computeField2()
        report("Path planner: computing path")
        self.pp.computePath()
        self.pp.drawPath()
        report("Path planner: optimizing path")
        self.pp.optimizePath()
        self.res = self.pp.getPathPoints()
        report(f"Path planner: Done !!! safety gap = {PathPlanner.SAFETY_GAP}")

    def control(self, d):
        self.adt.add(d)
        dt = self.adt.getAverage()
        if self.k < len(self.res):
            if self.lander.getPos().getDistance(self.res[-1]) < 100:
                self.moving_speed = 5
            point = self.res[self.k]
            vel = V.createVFromPolar(10, point.sub(self.lander.getPos()).getDegrees())
            r = self.moveToPoint(point, dt, vel, 5 if PathPlanner.SAFETY_GAP < 3 else self.moving_speed)
            if point.sub(self.lander.getPos()).getDistance() < 6:
                self.k += 1
                self.printConsoleMessage(f"{self.k}/{len(self.res)}")
                print(f"{self.k}/{len(self.res)}")
        else:
            r = V.createVFromPolar(self.map.getG().getDistance() / 2, -90)
        self.throttle = r.getDistance()
        self.theta = r.getDegrees()

    def moveToPoint(self, p, dt, vel, maxVel):
        if maxVel == -1:
            maxVel = 10
        fin = self.getFinalState(V.createVFromPolar(10, -self.lander.getVel().getDegrees()))
        curr = V.createVFromPolar(self.lander.getThrottle(), self.lander.getTheta())
        dth = fin.getDistance() - curr.getDistance()
        ddeg = fin.getDegrees() - curr.getDegrees()
        turn_time = max(dth / Lander.MAX_THROTTLE_ADJUST_RATE,
                        ddeg / Lander.MAX_ANGLE_CHANGE_RATE)
        xturn = self.lander.getVel().getDistance() * turn_time
        dec_time = self.lander.getVel().getDistance() / 10
        xdec = 0.5 * 4 * dec_time * dec_time
        xtotal = xturn + xdec
        dpos = p.sub(self.lander.getPos())
        if 3 * xtotal > dpos.getDistance():
            if vel is None and self.lander.getVel().getDistance() < 2:
                return self.moveTowards(V.createVFromPolar(dpos.getDistance(), dpos.getDegrees()), dt, 1)
            return self.moveTowards(V.createVFromPolar(vel.getDistance(), vel.getDegrees()), dt, 10)
        return self.moveTowards(V.createVFromPolar(maxVel, dpos.getDegrees()), dt, 10)

    def moveTowards(self, vel, dt, max_acc):
        sub = vel.sub(self.lander.getVel())
        if sub.getDistance() > max_acc:
            return self.getNextState(V.createVFromPolar(max_acc, sub.getDegrees()), dt)
        return self.getNextState(sub, dt)

    def accTo(self, acc, dt):
        if abs(self.lander.getVel().getDegrees() - acc.getDegrees()) < 5:
            k = self.getNextState(acc, dt)
            print(f"out1  {k}")
            return k
        print(f"curr vel {self.lander.getVel()}")
        t = V.createVFromPolar(self.lander.getVel().getDistance(), acc.getDegrees())
        print(f"wanted vel   {t}")
        t = t.sub(self.lander.getVel())
        print(f"wanted-curr   {t}")
        k = self.getNextState(t, dt)
        print(f"out2  {k}")
        return k

    def getNextState(self, acc, dt):
        fin = self.getFinalState(acc)
        curr = V.createVFromPolar(self.lander.getThrottle(), self.lander.getTheta())
        sub = fin.sub(curr)
        if curr.getDistance(fin) < 0.166:
            return fin
        return curr.add(V.createVFromPolar(0.1, sub.getDegrees()))

    def getFinalState(self, acc):
        res = None
        temp = acc.copy()
        count = 0
        while count < 100:
            res = temp.sub(self.map.getG())
            res = res.mult(self.lander.getMass())
            if (temp.getDegrees() == acc.getDegrees()
                    and Lander.MIN_THROTTLE <= res.getDistance() <= Lander.MAX_THROTTLE
                    and res.getDegrees() <= 0):
                break
            temp = V.createVFromPolar(temp.getDistance() - 1, acc.getDegrees())
            count += 1
        if res.getDistance() < 0.1:
            return V.createVFromPolar(0.001, -90)
        return res
