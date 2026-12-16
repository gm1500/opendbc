import math
import unittest

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL
from opendbc.car.gm.sierra_pitch import SierraPitch


def orientation(load):
  return [0., math.asin((load + 0.25) / ACCELERATION_DUE_TO_GRAVITY), 0.]


class TestSierraPitch(unittest.TestCase):
  def setUp(self):
    self.pitch = SierraPitch(DT_CTRL)

  def tick(self, load, speed=30., qualified=True):
    result = self.pitch.update(orientation(load), speed, qualified=qualified)
    self.assertIsNotNone(result)
    return result

  def test_fixed_reference_works_on_first_hill(self):
    for load in (0., -0.15, 0.15):
      self.pitch.reset()
      for _ in range(600):
        value = self.tick(load)
      self.assertAlmostEqual(value, load)

  def test_filter_and_limits(self):
    self.tick(0.)
    self.tick(0.51)
    self.assertAlmostEqual(self.pitch.filtered, 0.26)
    self.pitch.reset()
    for _ in range(250):
      value = self.tick(1.)
    self.assertAlmostEqual(value, 0.125)
    for load in (1., -1.):
      for _ in range(1600):
        previous = value
        value = self.tick(load)
        self.assertLessEqual(abs(value - previous), 0.001000001)
        self.assertLessEqual(abs(value), 0.5)
      self.assertAlmostEqual(value, math.copysign(0.5, load))

  def test_speed_permission_and_orientation(self):
    for vector, speed, valid in (([], 30., True), ([0., 0.], 30., True), ([0., math.nan, 0.], 30., True),
                                 ([0., 0.25, 0.], 30., True), (orientation(0.), math.inf, True),
                                 (orientation(0.), 24.99, True), (orientation(0.), 30., False)):
      for _ in range(100):
        self.tick(0.2)
      self.assertIsNone(self.pitch.update(vector, speed, qualified=valid))
      self.assertIsNone(self.pitch.filtered)
      self.assertAlmostEqual(self.tick(-0.2, speed=25.), -0.001 * 0.002)
