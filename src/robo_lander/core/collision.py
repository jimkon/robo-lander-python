from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from .landers import Lander
from ..maps.model import Map
from ..utils.geometry import V


@dataclass(frozen=True, slots=True)
class SegmentDistance:
    distance: float
    craft_point: V
    terrain_point: V


@dataclass(frozen=True, slots=True)
class CollisionResult:
    contact: bool
    closest_segment: tuple[V, V] | None
    # Keys are (polyline index, segment index) in map order.
    measurements: Mapping[tuple[int, int], SegmentDistance]
    horizontal_contact: bool | None = None

    @property
    def is_horizontal(self) -> bool:
        if self.horizontal_contact is not None:
            return self.horizontal_contact
        if self.closest_segment is None:
            return False
        first, second = self.closest_segment
        return first.getIntY() == second.getIntY() and first.getIntX() != second.getIntX()


class CollisionDetector(Protocol):
    def detect(self, map_ref: Map, collision_points: Sequence[V]) -> CollisionResult: ...


class BoxCollisionDetector:
    """Check the craft's collision pixels against map segments using the legacy distances."""

    CONTACT_DISTANCE = 1

    def detect(self, map_ref: Map, collision_points: Sequence[V]) -> CollisionResult:
        measurements = {}
        closest_segment = None
        closest_distance = None
        for line_index, line in enumerate(map_ref.getLines()):
            points = line.getPoints()
            if len(points) == 1:
                points = points * 2
            line_has_contact = False
            line_distance = None
            line_segment = None
            for segment_index, (first, second) in enumerate(zip(points, points[1:])):
                nearest = None
                for craft_point in collision_points:
                    terrain_point = first if first is second else craft_point.getPointClosestToLine(first, second)
                    distance = terrain_point.getDistance(craft_point)
                    if nearest is None or distance < nearest.distance:
                        nearest = SegmentDistance(distance, craft_point, terrain_point)
                if nearest is None:
                    raise ValueError("Collision detection needs at least one craft point")
                measurements[line_index, segment_index] = nearest
                if line_distance is None or nearest.distance < line_distance:
                    line_distance = nearest.distance
                    line_segment = (first, second)
                if nearest.distance < self.CONTACT_DISTANCE:
                    line_has_contact = True
            if line_distance is not None and (closest_distance is None or line_distance < closest_distance):
                closest_distance = line_distance
                closest_segment = line_segment
            if line_has_contact:
                return CollisionResult(True, closest_segment, measurements)
        return CollisionResult(False, closest_segment, measurements)


class HashMapCollisionDetector(CollisionDetector):
    def __init__(self, map_ref: Map, lander_ref: Lander):
        self.map_ref = map_ref
        self.lander_ref = lander_ref

        self.lookup = None
        self.init_lookup()

    def init_lookup(self) -> None:
        lookup = {}
        wall_lines = self.map_ref.getLines()

        for line in wall_lines:
            points = line.getPoints()
            if len(points) == 1:
                points = points * 2

            for i in range(len(points) - 1):
                p1, p2 = points[i], points[i + 1]
                start = np.array([p1.getIntX(), p1.getIntY()])
                end = np.array([p2.getIntX(), p2.getIntY()])
                steps = int(np.abs(end - start).max())
                # intermediate_points = np.rint(np.linspace(start, end, num=steps + 1)).astype(int).tolist()
                intermediate_points = np.linspace(start, end, num=steps + 1).astype(int).tolist()
                segment = (p1, p2)
                for inter_point in intermediate_points:
                    lookup[tuple(inter_point)] = segment
        self.lookup = lookup

    def detect(self, map_ref: Map, collision_points: Sequence[V]) -> CollisionResult:
        for collision_point in collision_points:
            point = (collision_point.getIntX(), collision_point.getIntY())
            segment = self.lookup.get(point)
            if segment is not None:
                return CollisionResult(True, segment, {})

        return CollisionResult(False, None, {})


class FastPixelDistanceCollisionDetector(CollisionDetector):
    def __init__(self, map_ref: Map, lander_ref: Lander, grouped=True):
        self.map_ref = map_ref
        self.lander_ref = lander_ref
        self.grouped = grouped

        self.all_wall_points = None
        self.all_landing_points = None
        self.init_touch_points()


    def init_touch_points(self) -> None:
        all_wall_points = []
        all_landing_points = []

        wall_lines = self.map_ref.getLines()
        for line in wall_lines:
            points = line.getPoints()
            if len(points) == 1:
                points = points * 2

            for i in range(len(points) - 1):
                p1, p2 = points[i], points[i + 1]
                start = np.array([p1.getIntX(), p1.getIntY()])
                end = np.array([p2.getIntX(), p2.getIntY()])
                steps = int(np.abs(end - start).max())
                # intermediate_points = np.rint(np.linspace(start, end, num=steps + 1)).astype(int).tolist()
                intermediate_points = np.linspace(start, end, num=steps + 1).astype(int).tolist()
                # segment = (p1, p2)
                # is_landing_point = p1[0] == p2[0] and p1[1] != p2[1]
                is_landing_point = p1.getIntY() == p2.getIntY() and p1.getIntX() != p2.getIntX()

                if is_landing_point:
                    all_landing_points.extend(intermediate_points)
                else:
                    all_wall_points.extend(intermediate_points)

        self.all_wall_points = np.array(all_wall_points)
        self.all_landing_points = np.array(all_landing_points)

    @staticmethod
    def check_contact(point, other_points, min_dist_threshold=0.0) -> int | None:
        if len(other_points) == 0:
            return None

        dists = np.linalg.norm(other_points-point, axis=1)
        argmin = np.argmin(dists)
        min_dist = dists[argmin]
        if min_dist <= min_dist_threshold:
            return int(argmin)
        return None

    @staticmethod
    def check_contact_grouped(points, other_points, min_dist_threshold=0.0) -> int | None:
        if len(points) == 0 or len(other_points) == 0:
            return None

        dists = np.linalg.norm(points[:, None, :] - other_points[None, :, :], axis=-1)
        hits = np.flatnonzero((dists <= min_dist_threshold).any(axis=1))
        return int(hits[0]) if hits.size else None


    def check_contact_with_wall(self, point):
        if len(self.all_wall_points) == 0:
            return None

        contact_point_idx = self.check_contact(point, self.all_wall_points)
        if contact_point_idx is None:
            return None

        contact_point = self.all_wall_points[contact_point_idx]
        segment = (V(contact_point[0], contact_point[1]), V(contact_point[0], contact_point[1]+1))
        return segment

    def check_contact_with_landing_base(self, point):
        if len(self.all_landing_points) == 0:
            return None

        contact_point_idx = self.check_contact(point, self.all_landing_points)
        if contact_point_idx is None:
            return None

        contact_point = self.all_landing_points[contact_point_idx]
        segment = (V(contact_point[0], contact_point[1]), V(contact_point[0]+1, contact_point[1]))
        return segment

    def detect(self, map_ref: Map, collision_points: Sequence[V]) -> CollisionResult:
        if self.grouped:
            return self.detect_grouped(map_ref, collision_points)
        else:
            return self.detect_seq(map_ref, collision_points)

    def detect_seq(self, map_ref: Map, collision_points: Sequence[V]) -> CollisionResult:
        for collision_point in collision_points:
            point = (collision_point.getIntX(), collision_point.getIntY())
            if self.check_contact(point, self.all_wall_points) is not None:
                return CollisionResult(True, None, {})

            if self.check_contact(point, self.all_landing_points) is not None:
                return CollisionResult(True, None, {}, horizontal_contact=True)

        return CollisionResult(False, None, {})

    def detect_grouped(self, map_ref: Map, collision_points: Sequence[V]) -> CollisionResult:
        points = np.array([(point.getIntX(), point.getIntY()) for point in collision_points])
        wall_index = self.check_contact_grouped(points, self.all_wall_points)
        landing_index = self.check_contact_grouped(points, self.all_landing_points)
        # Match sequential order, with wall contact winning ties at the same craft point.
        if landing_index is not None and (wall_index is None or landing_index < wall_index):
            return CollisionResult(True, None, {}, horizontal_contact=True)
        return CollisionResult(wall_index is not None, None, {})


class FastPixelDistanceCollisionDetectorSeq(FastPixelDistanceCollisionDetector):
    def __init__(self, map_ref: Map, collision_points: Sequence[V]):
        super().__init__(map_ref, collision_points, grouped=False)


class FastPixelDistanceCollisionDetectorGrouped(FastPixelDistanceCollisionDetector):
    def __init__(self, map_ref: Map, collision_points: Sequence[V]):
        super().__init__(map_ref, collision_points, grouped=True)

