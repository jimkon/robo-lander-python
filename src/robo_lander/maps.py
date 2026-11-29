import json

from robo_lander.legacy_map import read_java_map, JAVA_MAP_HEADER
from robo_lander.misc import UNMEASURED_DISTANCE, Line, V
from robo_lander.paths import map_path


class Map:
    def __init__(self, lines=(), gravity=None, start_x=0, start_y=0):
        self.lines = []
        self.gravity = gravity
        self.starting_x, self.starting_y = start_x, start_y
        self.minx = self.maxx = self.miny = self.maxy = 0
        self.closestLineSegment = None
        for line in lines:
            self.addLine(line)

    def checkIfClosestLineIsHorizontal(self):
        first_point, second_point = self.closestLineSegment.getPoints()
        return first_point.getIntY() == second_point.getIntY()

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

    def draw(self, canvas, scaleX, scaleY, x, y):
        if self.closestLineSegment is not None:
            first_point, second_point = self.closestLineSegment.getPoints()
            canvas.create_line(first_point.getIntX(), first_point.getIntY(), second_point.getIntX(), second_point.getIntY(), fill="red")

    def getWidth(self):
        return self.maxx - self.minx

    def getHeight(self):
        return self.maxy - self.miny

    def checkCollision(self, collision_points):
        closest_distance = UNMEASURED_DISTANCE
        for line in self.lines:
            line.computeDistances(collision_points)
            if line.getMinDistance() < closest_distance or closest_distance == UNMEASURED_DISTANCE:
                closest_distance = line.getMinDistance()
                self.closestLineSegment = line.getClosestLineSegmentToLander()
            if line.hasContact():
                return True
        return False
