import json

from robo_lander.legacy_map import read_java_map, JAVA_MAP_HEADER
from robo_lander.misc import Line, V
from robo_lander.paths import map_path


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
