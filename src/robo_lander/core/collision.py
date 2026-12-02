import dataclasses
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from .landers import Lander
from ..maps.model import Map
from ..utils.geometry import V, Line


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

    @property
    def is_horizontal(self) -> bool:
        if self.closest_segment is None:
            return False
        first, second = self.closest_segment
        return first.getIntY() == second.getIntY()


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
            line_has_contact = False
            line_distance = None
            line_segment = None
            for segment_index, (first, second) in enumerate(zip(points, points[1:])):
                nearest = None
                for craft_point in collision_points:
                    terrain_point = craft_point.getPointClosestToLine(first, second)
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


@dataclass(frozen=True, slots=True)
class OverlayCollisionResult:
    contact: bool
    is_horizontal: bool | None
    measurements: dict = dataclasses.field(default_factory=dict)


class HashMapCollisionDetector(CollisionDetector):
    def __init__(self, map_ref: Map, lander_ref: Lander,
                 simulation_window=tuple[int, int]):
        self.map_ref = map_ref
        self.lander_ref = lander_ref
        # self.collision_box_max_x = simulation_window[0]
        # self.collision_box_max_y = simulation_window[1]

        self.lookup = None
        self.init_lookup()

    def init_lookup(self) -> None:
        lookup = {}
        wall_lines = self.map_ref.getLines()

        for line_index, line in enumerate(wall_lines):
            points = line.getPoints()
            if len(points) == 0:
                # continue
                raise NotImplementedError("Collision detection needs at least two points: len(points) == 0")
            if len(points) == 1:
                # points = [points[0]]*2
                raise NotImplementedError("Collision detection needs at least two points: len(points) == 1")

            for i in range(len(points) - 1):
                p1, p2 = points[i], points[i + 1]
                start = np.array([p1.getIntX(), p1.getIntY()])
                end = np.array([p2.getIntX(), p2.getIntY()])
                steps = int(np.abs(end - start).max())
                # intermediate_points = np.rint(np.linspace(start, end, num=steps + 1)).astype(int).tolist()
                intermediate_points = np.linspace(start, end, num=steps + 1).astype(int).tolist()
                is_landing_base = bool(start[1] == end[1])
                for inter_point in intermediate_points:
                    lookup[tuple(inter_point)] = {
                        "line_index": line_index,
                        "landing_base": is_landing_base,
                        "point": inter_point
                    }
        self.lookup = lookup

    def detect(self, map_ref: Map, collision_points: Sequence[V]) -> CollisionResult:
        for collision_point in collision_points:
            point = (collision_point.getIntX(), collision_point.getIntY())
            if point not in self.lookup:
                continue

            lookup_result = self.lookup[point]
            return OverlayCollisionResult(True, lookup_result["landing_base"], {})


        return OverlayCollisionResult(False, None, {})

