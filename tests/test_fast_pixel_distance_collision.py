import unittest
from unittest.mock import Mock

from robo_lander.core.collision import FastPixelDistanceCollisionDetector
from robo_lander.core.landers import Lander
from robo_lander.maps.model import Map
from robo_lander.utils.geometry import Line, V


class FastPixelDistanceCollisionDetectorTests(unittest.TestCase):
    def detect(self, terrain, craft_points):
        detector = FastPixelDistanceCollisionDetector(terrain, Mock(spec=Lander))
        return detector.detect(terrain, craft_points)

    def test_horizontal_contact_at_segment_interior_and_endpoint(self):
        terrain = Map([Line(V(10, 10), V(30, 10))])
        for x in (20, 30):
            with self.subTest(x=x):
                result = self.detect(terrain, [V(x, 10)])

                self.assertTrue(result.contact)
                self.assertTrue(result.is_horizontal)
                self.assertEqual(result.measurements, {})

    def test_sloped_contact_is_not_horizontal(self):
        terrain = Map([Line(V(10, 10), V(20, 20))])

        result = self.detect(terrain, [V(15, 15)])

        self.assertTrue(result.contact)
        self.assertFalse(result.is_horizontal)

    def test_contact_can_occur_after_the_first_craft_point(self):
        terrain = Map([Line(V(10, 10), V(30, 10))])

        result = self.detect(terrain, [V(20, 20), V(20, 10)])

        self.assertTrue(result.contact)

    def test_vertical_contact_is_not_a_landing_base(self):
        terrain = Map([Line(V(10, 10), V(10, 20))])

        result = self.detect(terrain, [V(10, 15)])

        self.assertTrue(result.contact)
        self.assertFalse(result.is_horizontal)

    def test_miss_returns_no_measurements(self):
        terrain = Map([Line(V(10, 10), V(30, 10))])

        result = self.detect(terrain, [V(20, 20), V(40, 10)])

        self.assertFalse(result.contact)
        self.assertFalse(result.is_horizontal)
        self.assertEqual(result.measurements, {})

    def test_empty_lines_are_skipped(self):
        terrain = Map([Line(), Line(V(10, 10), V(30, 10))])

        self.assertTrue(self.detect(terrain, [V(20, 10)]).contact)
        self.assertFalse(self.detect(Map([Line()]), [V(0, 0)]).contact)

    def test_single_point_contact_is_not_a_landing_base(self):
        point = V(20, 10)
        terrain = Map([Line(point)])

        result = self.detect(terrain, [V(20, 10)])

        self.assertTrue(result.contact)
        self.assertFalse(result.is_horizontal)
        self.assertEqual(result.closest_segment, (point, point))
        self.assertEqual(result.measurements, {})
        self.assertFalse(self.detect(terrain, [V(21, 10)]).contact)
