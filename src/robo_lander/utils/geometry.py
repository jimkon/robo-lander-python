import math
from collections.abc import Iterable

import numpy as np

JAVA_INT_MIN = -(2 ** 31)
JAVA_INT_MAX = 2 ** 31 - 1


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
        self.x, self.y = 0, 0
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


def rotate_and_translate_points(
    points: Iterable[tuple[float, float]],
    *,
    source_origin: tuple[float, float],
    target_origin: V,
    angle_degrees: float,
) -> list[V]:
    """LEGACY: Rotate points about the source origin, then move that origin to the target."""
    source_x, source_y = source_origin
    target_x, target_y = target_origin.getX(), target_origin.getY()
    angle = math.radians(angle_degrees)
    sin_angle, cos_angle = math.sin(angle), math.cos(angle)
    transformed_points = []
    for x, y in points:
        relative_x, relative_y = x - source_x, y - source_y
        rotated_x = relative_x * cos_angle - relative_y * sin_angle
        rotated_y = relative_x * sin_angle + relative_y * cos_angle
        transformed_points.append(V(rotated_x + target_x, rotated_y + target_y))
    return transformed_points


class PointSet2D:
    """A collection of 2D points stored relative to a fixed local origin."""

    def __init__(
        self,
        points: Iterable[tuple[float, float]],
        *,
        source_origin: tuple[float, float],
    ):
        coordinates = np.asarray(tuple(points), dtype=float)
        if coordinates.shape == (0,):
            coordinates = coordinates.reshape(0, 2)
        if coordinates.ndim != 2 or coordinates.shape[1] != 2:
            raise ValueError("Each point must contain an x and a y coordinate")
        self._local_points = coordinates - source_origin

    def to_world(self, *, target_origin: V, angle_degrees: float) -> list[V]:
        """Rotate the local points and place their origin at the target position."""
        angle = math.radians(angle_degrees)
        sin_angle, cos_angle = math.sin(angle), math.cos(angle)
        rotation_matrix = np.array([[cos_angle, -sin_angle], [sin_angle, cos_angle]])
        rotated_points = self._local_points @ rotation_matrix.T
        world_points = rotated_points + (target_origin.getX(), target_origin.getY())
        return [V(point[0], point[1]) for point in world_points]


def rotate_and_translate_points_np_optimized(
    points: Iterable[tuple[float, float]],
    *,
    source_origin: tuple[float, float],
    target_origin: V,
    angle_degrees: float,
) -> list[V]:
    """Apply a one-off transform using a NumPy point set."""
    return PointSet2D(points, source_origin=source_origin).to_world(
        target_origin=target_origin,
        angle_degrees=angle_degrees,
    )

class Line:
    def __init__(self, *points):
        if len(points) == 1 and not isinstance(points[0], V):
            points = tuple(points[0])
        self.points = [None] * len(points)
        self.minx = self.miny = self.maxx = self.maxy = 0
        self.printDistances = True
        for i, v in enumerate(points):
            self.addV(v, i)

    def getPoints(self):
        return self.points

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

    def getWidth(self):
        return self.maxx - self.minx

    def getHeight(self):
        return self.maxy - self.miny
