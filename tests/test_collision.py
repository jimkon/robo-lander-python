import math
import unittest

from robo_lander.core.collision import BoxCollisionDetector
from robo_lander.maps.model import Map
from robo_lander.utils.geometry import Line, V


class BoxCollisionDetectorTests(unittest.TestCase):
    def setUp(self):
        self.detector = BoxCollisionDetector()

    def test_contact_requires_distance_strictly_below_one_pixel(self):
        terrain = Map([Line(V(10, 10), V(30, 10))])

        for y, contact in ((10, True), (10.5, True), (11, False), (11.5, False)):
            with self.subTest(y=y):
                result = self.detector.detect(terrain, [V(20, y)])

                self.assertIs(result.contact, contact)
                self.assertAlmostEqual(result.measurements[0, 0].distance, y - 10)
                self.assertTrue(result.is_horizontal)

    def test_measurement_selects_the_closest_craft_pixel_and_its_projection(self):
        terrain = Map([Line(V(10, 10), V(30, 10))])
        nearest = V(21, 12)

        result = self.detector.detect(terrain, [V(16, 15), nearest, V(26, 16)])

        measurement = result.measurements[0, 0]
        self.assertIs(measurement.craft_point, nearest)
        self.assertAlmostEqual(measurement.terrain_point.getX(), 21)
        self.assertAlmostEqual(measurement.terrain_point.getY(), 10)
        self.assertAlmostEqual(measurement.distance, 2)

    def test_projection_outside_segment_uses_nearer_endpoint(self):
        endpoint = V(10, 10)
        terrain = Map([Line(endpoint, V(30, 10))])

        result = self.detector.detect(terrain, [V(4, 14)])

        measurement = result.measurements[0, 0]
        self.assertIs(measurement.terrain_point, endpoint)
        self.assertAlmostEqual(measurement.distance, math.sqrt(52))

    def test_finishes_contacting_polyline_and_skips_later_polylines(self):
        first, corner = V(10, 10), V(30, 10)
        terrain = Map([Line(first, corner, V(30, 20)), Line(V(10, 10.5), V(30, 10.5))])

        result = self.detector.detect(terrain, [V(20, 10.5)])

        self.assertTrue(result.contact)
        self.assertEqual(result.closest_segment, (first, corner))
        self.assertEqual(set(result.measurements), {(0, 0), (0, 1)})

    def test_closest_segment_uses_map_order_for_equal_distances(self):
        first = Line(V(10, 10), V(30, 10))
        second = Line(V(10, 14), V(30, 14))
        terrain = Map([first, second])

        result = self.detector.detect(terrain, [V(20, 12)])

        self.assertFalse(result.contact)
        self.assertEqual(result.closest_segment, tuple(first.getPoints()))
        self.assertAlmostEqual(result.measurements[0, 0].distance, 2)
        self.assertAlmostEqual(result.measurements[1, 0].distance, 2)

    def test_empty_terrain_returns_no_measurements(self):
        result = self.detector.detect(Map(), [V(20, 12)])

        self.assertFalse(result.contact)
        self.assertFalse(result.is_horizontal)
        self.assertIsNone(result.closest_segment)
        self.assertEqual(result.measurements, {})

    def test_terrain_requires_at_least_one_craft_pixel(self):
        terrain = Map([Line(V(10, 10), V(30, 10))])

        with self.assertRaisesRegex(ValueError, "at least one craft point"):
            self.detector.detect(terrain, [])

    def test_single_point_contact_uses_distance_and_is_not_a_landing_base(self):
        point = V(20, 10)
        terrain = Map([Line(), Line(point)])

        for y, contact in ((10, True), (10.75, True), (11, False)):
            with self.subTest(y=y):
                result = self.detector.detect(terrain, [V(20, y)])

                self.assertIs(result.contact, contact)
                self.assertFalse(result.is_horizontal)
                self.assertEqual(result.closest_segment, (point, point))
                self.assertEqual(set(result.measurements), {(1, 0)})
                self.assertEqual(result.measurements[1, 0].distance, y - 10)
