"""Grade feedforward changes force allocation without changing the kinematic command."""
import math
import unittest

from opendbc.car import structs
from opendbc.car.gm.carcontroller import get_sierra_grade_accel
from opendbc.car.gm.tests.test_sierra_torque import LongCtrlState, command, interface
from opendbc.car.gm.values import CAR


class TestSierraGradeCompensation(unittest.TestCase):
  def test_absent_or_invalid_grade_preserves_mapping(self):
    for accel in (-4., -.6, -.4, 0., 1., 2.):
      base = command(interface(), 120. / 3.6, accel)
      for grade, valid in ((0., False), (.2, False), (.5001, True), (-.5001, True),
                           (math.nan, True), (math.inf, True), (-math.inf, True)):
        with self.subTest(accel=accel, grade=grade, valid=valid):
          out = command(interface(), 120. / 3.6, accel, grade_accel=grade, grade_valid=valid)
          self.assertEqual((out.gas, out.brake), (base.gas, base.brake))

  def test_uphill_and_downhill_use_mass_radius_force_term(self):
    speed = 120. / 3.6
    for grade in (-.194, .194):
      ci = interface()
      base = command(ci, speed, .2)
      out = command(ci, speed, .2, grade_accel=grade, grade_valid=True)
      self.assertAlmostEqual(out.gas - base.gas, 2586. * .419 * grade, delta=1.)
      self.assertEqual(out.brake, 0.)
      self.assertAlmostEqual(out.accel, .2)

  def test_qualification_is_checked_at_actuation_boundary(self):
    for active, state, speed, expected in ((True, LongCtrlState.pid, 25., .2),
                                          (True, LongCtrlState.pid, 24.99, 0.),
                                          (False, LongCtrlState.pid, 33., 0.),
                                          (True, LongCtrlState.stopping, 33., 0.),
                                          (True, LongCtrlState.off, 33., 0.),
                                          (True, LongCtrlState.starting, 33., 0.),
                                          (True, LongCtrlState.pid, math.nan, 0.),
                                          (True, LongCtrlState.pid, math.inf, 0.)):
      with self.subTest(active=active, state=state, speed=speed):
        ci = interface()
        ci.CS.out = structs.CarState(vEgo=speed).as_reader()
        cc = structs.CarControl(longActive=active)
        cc.actuators.longControlState = state
        cc.gradeCompensation.accel = .2
        cc.gradeCompensation.valid = True
        self.assertAlmostEqual(get_sierra_grade_accel(cc, ci.CS), expected)

  def test_stopping_low_speed_and_inactive_are_unchanged(self):
    for speed, stopping, active in ((0., True, True), (30., True, True), (24., False, True), (30., False, False)):
      with self.subTest(speed=speed, stopping=stopping, active=active):
        base = command(interface(), speed, -.4, stopping=stopping, active=active)
        grade = command(interface(), speed, -.4, stopping=stopping, active=active, grade_accel=.5, grade_valid=True)
        self.assertEqual((grade.gas, grade.brake), (base.gas, base.brake))

  def test_grade_uses_same_coast_and_friction_allocation(self):
    speed = 120. / 3.6
    ci = interface()
    ci.CS.out = structs.CarState(vEgo=speed).as_reader()
    accel = (-80. - ci.CC.accel_to_torque(0., ci.CS)) / (2586. * .419)
    coast = command(interface(), speed, accel)
    uphill = command(interface(), speed, accel, grade_accel=.1, grade_valid=True)
    downhill = command(interface(), speed, accel, grade_accel=-.1, grade_valid=True)
    self.assertEqual(coast.gas, -80.)
    self.assertEqual(coast.brake, 0.)
    self.assertGreater(uphill.gas, 0.)
    self.assertEqual(uphill.brake, 0.)
    self.assertEqual(downhill.gas, -540.)
    self.assertGreater(downhill.brake, 0.)

  def test_existing_actuator_limits_still_apply(self):
    for accel, grade, gas, brake in ((2., .5, 2450., 0.), (10., .5, 2450., 0.),
                                   (-4., -.5, -540., 400.), (-10., -.5, -540., 400.)):
      with self.subTest(accel=accel, grade=grade):
        out = command(interface(), 120. / 3.6, accel, grade_accel=grade, grade_valid=True)
        self.assertEqual((out.gas, out.brake), (gas, brake))

  def test_other_gm_ports_ignore_grade_field(self):
    for candidate in (CAR.CHEVROLET_BOLT_EUV, CAR.GMC_ACADIA):
      for accel in (-2., 0., 1.):
        with self.subTest(candidate=candidate, accel=accel):
          base = command(interface(candidate), 30., accel)
          grade = command(interface(candidate), 30., accel, grade_accel=.5, grade_valid=True)
          self.assertEqual((grade.gas, grade.brake), (base.gas, base.brake))
