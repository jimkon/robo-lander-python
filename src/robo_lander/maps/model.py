import json

from robo_lander.maps.legacy import read_java_map, JAVA_MAP_HEADER
from robo_lander.utils.geometry import Line, V
from robo_lander.utils.paths import map_path


class Map:
    def __init__(self, lines=(), gravity=None, start_x=0, start_y=0, *, name=None):
        self.lines = []
        self.name = name
        self.gravity = gravity
        self.starting_x, self.starting_y = start_x, start_y
        self.minx = self.maxx = self.miny = self.maxy = 0
        for line in lines:
            self.addLine(line)

    @staticmethod
    def load(path):
        source = map_path(path)
        raw = source.read_bytes()
        data = read_java_map(raw) if raw.startswith(JAVA_MAP_HEADER) else json.loads(raw)
        lines = []
        for entry in data["lines"]:
            line = Line(V(*point) for point in entry["points"])
            line.setPrintDistances(entry["printDistances"])
            lines.append(line)
        return Map(lines, V(*data["gravity"]), *data["start"], name=source.name)

    def save(self, path):
        data = {
            "gravity": [self.gravity.getX(), self.gravity.getY()],
            "start": [self.starting_x, self.starting_y],
            "lines": [
                {"points": [[points.getX(), points.getY()] for points in line.getPoints()],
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
            points = line.getPoints()
            for i in range(len(points) - 1):
                if points[i].getIntY() == points[i + 1].getIntY():
                    return Line(points[i], points[i + 1])
        return None

    def getGravity(self):
        return self.gravity

    def setGravity(self, gravity):
        self.gravity = gravity

    def getStartingX(self):
        return self.starting_x

    def setStartingX(self, starting_x):
        self.starting_x = starting_x

    def getStartingY(self):
        return self.starting_y

    def setStartingY(self, starting_y):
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

    def getWidth(self):
        return self.maxx - self.minx

    def getHeight(self):
        return self.maxy - self.miny

