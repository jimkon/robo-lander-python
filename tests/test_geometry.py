import math
import unittest
from functools import partial

from robo_lander.core.collision import BoxCollisionDetector
from robo_lander.core.engine import Engine
from robo_lander.core.landers import Lander
from robo_lander.core.physics import LanderPhysics
from robo_lander.maps.model import Map
from robo_lander.utils.geometry import (
    Line,
    PointSet2D,
    V,
    rotate_and_translate_points,
    rotate_and_translate_points_np_optimized,
)


class PointTransformCases:
    def test_fractional_angle_rotates_an_off_center_point(self):
        transform = self.make_transform([(3, 2)], source_origin=(1, 2))

        point, = transform(target_origin=V(-4, 5.25), angle_degrees=22.5)

        self.assertAlmostEqual(point.getX(), -4 + math.sqrt(2 + math.sqrt(2)))
        self.assertAlmostEqual(point.getY(), 5.25 + math.sqrt(2 - math.sqrt(2)))

    def test_transforms_can_reuse_the_same_local_points(self):
        transform = self.make_transform([(2, 1), (1, 3)], source_origin=(1, 1))
        poses = (
            (V(10, 20), 0, ((11, 20), (10, 22))),
            (V(3, 4), 90, ((3, 5), (1, 4))),
            (V(10, 20), 0, ((11, 20), (10, 22))),
        )

        for position, angle, expected in poses:
            with self.subTest(position=position, angle=angle):
                first, second = transform(target_origin=position, angle_degrees=angle)
                for point, (x, y) in zip((first, second), expected):
                    self.assertAlmostEqual(point.getX(), x)
                    self.assertAlmostEqual(point.getY(), y)

    def test_transform_accepts_a_generator_and_preserves_point_order(self):
        coordinates = ((x, y) for x, y in ((3, 2), (1, 5), (3, 2)))
        transform = self.make_transform(coordinates, source_origin=(1, 2))

        transformed = transform(target_origin=V(4, 5), angle_degrees=0)

        self.assertEqual([(point.getX(), point.getY()) for point in transformed],
                         [(6, 5), (4, 8), (6, 5)])

    def test_empty_point_set_transforms_to_an_empty_list(self):
        transform = self.make_transform(iter(()), source_origin=(1, 2))

        self.assertEqual(transform(target_origin=V(4, 5), angle_degrees=22.5), [])

    def test_transformed_point_rounds_at_the_half_pixel_boundary(self):
        transform = self.make_transform([(1, 2)], source_origin=(1, 2))
        cases = (
            (math.nextafter(10.5, 10.0), 10),
            (10.5, 10),
            (math.nextafter(10.5, 11.0), 11),
        )
        for x, expected_pixel in cases:
            with self.subTest(x=x):
                point, = transform(target_origin=V(x, 20), angle_degrees=0)

                self.assertEqual((point.getIntX(), point.getIntY()), (expected_pixel, 20))


class LegacyPointTransformTests(PointTransformCases, unittest.TestCase):
    def make_transform(self, points, *, source_origin):
        return partial(rotate_and_translate_points, points, source_origin=source_origin)


class NumPyPointTransformTests(PointTransformCases, unittest.TestCase):
    def make_transform(self, points, *, source_origin):
        return partial(rotate_and_translate_points_np_optimized, points, source_origin=source_origin)


class PointSet2DTests(PointTransformCases, unittest.TestCase):
    def make_transform(self, points, *, source_origin):
        return PointSet2D(points, source_origin=source_origin).to_world


class CollisionPointGeometryTests(unittest.TestCase):
    def test_empty_collision_mask_through_the_engine(self):
        terrain = Map([Line(V(10, 20), V(30, 20))])
        physics = LanderPhysics(1, V(0, 0), V(0, 0))
        lander = Lander(20, 20, 0, 100, physics, collision_pixels=())

        default_engine = Engine(terrain, lander)
        self.assertFalse(default_engine.refresh_collision().contact)

        box_engine = Engine(terrain, lander, collision_detector=BoxCollisionDetector())
        with self.assertRaisesRegex(ValueError, "at least one craft point"):
            box_engine.refresh_collision()
