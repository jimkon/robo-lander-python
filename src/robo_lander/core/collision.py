from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Protocol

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

