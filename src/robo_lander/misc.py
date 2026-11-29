import math


JAVA_INT_MIN = -(2 ** 31)
JAVA_INT_MAX = 2 ** 31 - 1
UNMEASURED_DISTANCE = -1


def java_int(value):
    if math.isnan(value):
        return 0
    return int(max(JAVA_INT_MIN, min(JAVA_INT_MAX, value)))


def java_divide(numerator, denominator):
    if denominator == 0:
        if numerator == 0:
            return math.nan
        return math.copysign(math.inf, numerator) * math.copysign(1, denominator)
    return numerator / denominator


class V:
    STRAIGHT_ANGLE = 180
    RIGHT_ANGLE = 90
    SEGMENT_ANGLE_TOLERANCE = 0.1

    def __init__(self, x, y):
        self.setXY(x, y)

    def copy(self):
        return V(self.x, self.y)

    def setXY(self, x, y):
        self.x, self.y = float(x), float(y)

    def getX(self):
        return self.x

    def getY(self):
        return self.y

    def getIntX(self):
        x = java_int(self.x)
        return x + 1 if self.x - x > 0.5 else x

    def getIntY(self):
        y = java_int(self.y)
        return y + 1 if self.y - y > 0.5 else y

    def add(self, v):
        return V(self.x + v.x, self.y + v.y)

    def sub(self, v):
        return V(self.x - v.x, self.y - v.y)

    def mult(self, c):
        return V(self.x * c, self.y * c)

    def dotProduct(self, v):
        return self.x * v.x + self.y * v.y

    def invert(self):
        return self.mult(-1)

    def getDistance(self, v=None, v3=None):
        if v3 is not None:
            return self.getDistance(self.getPointClosestToLine(v, v3))
        if v is not None:
            return self.sub(v).getDistance()
        return math.sqrt(self.x * self.x + self.y * self.y)

    def getPointClosestToLine(self, v2, v3):
        line = v3.sub(v2)
        relative = self.sub(v2)
        xd = relative.getDistance() * math.cos(math.radians(relative.getDegrees(line)))
        vp = V.createVFromPolar(xd, line.getDegrees()).add(v2)
        if vp.checkIfBelongsToLine(v2, v3):
            return vp
        return v2 if self.getDistance(v2) < self.getDistance(v3) else v3

    def getDegrees(self, v=None, v3=None):
        if v3 is not None:
            return v.sub(self).getDegrees(v3.sub(self))
        if v is None:
            return math.degrees(math.atan2(self.y, self.x))
        cosine = java_divide(self.dotProduct(v), self.getDistance() * v.getDistance())
        return math.degrees(math.acos(cosine)) if -1 <= cosine <= 1 else math.nan

    def checkIfBelongsToLine(self, v2, v3):
        if self == v2 or self == v3:
            return True
        d = self.getDegrees(v2, v3)
        return (self.STRAIGHT_ANGLE - self.SEGMENT_ANGLE_TOLERANCE
                < d < self.STRAIGHT_ANGLE + self.SEGMENT_ANGLE_TOLERANCE)

    def getMiddlePoint(self):
        return V.createVFromPolar(self.getDistance() / 2, self.getDegrees())

    def getVerticalUnitVector(self):
        return V.createVFromPolar(1, self.getDegrees() + self.RIGHT_ANGLE)

    @staticmethod
    def getLinePoints(x0, y0, x1=None, y1=None):
        if isinstance(x0, V):
            v0, v1 = x0, y0
            x0, y0, x1, y1 = v0.getIntX(), v0.getIntY(), v1.getIntX(), v1.getIntY()
        points = []
        w, h = x1 - x0, y1 - y0
        dx1 = (w > 0) - (w < 0)
        dy1 = (h > 0) - (h < 0)
        dx2, dy2 = dx1, 0
        longest, shortest = abs(w), abs(h)
        if longest <= shortest:
            longest, shortest = abs(h), abs(w)
            dy2, dx2 = dy1, 0
        numerator = longest >> 1
        for _ in range(longest + 1):
            points.append(V(x0, y0))
            numerator += shortest
            if numerator >= longest:
                numerator -= longest
                x0 += dx1
                y0 += dy1
            else:
                x0 += dx2
                y0 += dy2
        return points

    def __eq__(self, other):
        return (isinstance(other, V) and self.getIntX() == other.getIntX()
                and self.getIntY() == other.getIntY())

    def print(self):
        print(self)

    def __str__(self):
        return f"X={self.x} Y={self.y}   Distance={self.getDistance()} Degrees={self.getDegrees()}"

    @staticmethod
    def createVFromPolar(dist, degr):
        return V(dist * math.cos(math.radians(degr)), dist * math.sin(math.radians(degr)))


class Line:
    DISTANCE_LABEL_OFFSET = 20
    DISTANCE_OVERLAY_LIMIT = 130
    CONTACT_DISTANCE = 1

    def __init__(self, *points):
        if len(points) == 1 and not isinstance(points[0], V):
            points = tuple(points[0])
        self.points = [None] * len(points)
        self.closest_point_pairs = [[None, None] for _ in range(len(points) - 1)]
        self.distance_labels = [[0, 0, UNMEASURED_DISTANCE] for _ in range(len(points) - 1)]
        self.minx = self.miny = self.maxx = self.maxy = 0
        self.closest_segment = None
        self.minimum_distance = UNMEASURED_DISTANCE
        self.printDistances = True
        for i, v in enumerate(points):
            self.addV(v, i)

    def getPoints(self):
        return self.points

    def getClosestLineSegmentToLander(self):
        return self.closest_segment

    def getMinDistance(self):
        return self.minimum_distance

    def getMinx(self):
        return self.minx

    def getMiny(self):
        return self.miny

    def getMaxx(self):
        return self.maxx

    def getMaxy(self):
        return self.maxy

    def setPrintDistances(self, printDistances):
        self.printDistances = printDistances

    def addV(self, v, i):
        self.points[i] = v
        if v.getIntX() < self.minx:
            self.minx = v.getIntX()
        if v.getIntX() > self.maxx:
            self.maxx = v.getIntX()
        if v.getIntY() < self.miny:
            self.miny = v.getIntX()
        if v.getIntY() > self.maxy:
            self.maxy = v.getIntX()
        if i >= 1:
            p1, p2 = self.points[i - 1], self.points[i]
            mid = p2.sub(p1).getMiddlePoint().add(p1)
            p = mid.getVerticalUnitVector().mult(self.DISTANCE_LABEL_OFFSET).add(mid)
            self.distance_labels[i - 1] = [p.getX(), p.getY(), UNMEASURED_DISTANCE]

    def computeDistances(self, v):
        self.minimum_distance = UNMEASURED_DISTANCE
        for i in range(len(self.points) - 1):
            p1, p2 = self.points[i], self.points[i + 1]
            closest_lander = closest_line = None
            segment_distance = UNMEASURED_DISTANCE
            for temp in v:
                closest_point = temp.getPointClosestToLine(p1, p2)
                d = closest_point.getDistance(temp)
                if segment_distance > d or segment_distance == UNMEASURED_DISTANCE:
                    segment_distance, closest_lander, closest_line = d, temp, closest_point
                    if d < self.minimum_distance or self.minimum_distance == UNMEASURED_DISTANCE:
                        self.minimum_distance = d
                        self.closest_segment = Line(p1, p2)
            if closest_lander is None or closest_line is None:
                print("ERROR lander line")
                raise SystemExit(1)
            self.closest_point_pairs[i] = [closest_lander, closest_line]
            self.distance_labels[i][2] = segment_distance

    def hasContact(self):
        for temp in self.distance_labels:
            if temp[2] < self.CONTACT_DISTANCE:
                return True
        return False

    def draw(self, canvas, scaleX, scaleY, x, y):
        for i in range(len(self.points) - 1):
            p1, p2 = self.points[i], self.points[i + 1]
            color = "blue" if p1.getY() == p2.getY() else "white"
            canvas.create_line(int(p1.getIntX() * scaleX), int(p1.getIntY() * scaleY),
                               int(p2.getIntX() * scaleX), int(p2.getIntY() * scaleY),
                               fill=color)
            if self.printDistances:
                tx, ty, distance = self.distance_labels[i]
                a, b = self.closest_point_pairs[i]
                if distance < self.DISTANCE_OVERLAY_LIMIT and a is not None and b is not None:
                    canvas.create_text(int(tx), int(ty), text=str(java_int(distance)),
                                       fill=color, anchor="sw")
                    canvas.create_line(a.getIntX(), a.getIntY(), b.getIntX(), b.getIntY(),
                                       fill="green")

    def getWidth(self):
        return self.maxx - self.minx

    def getHeight(self):
        return self.maxy - self.miny
