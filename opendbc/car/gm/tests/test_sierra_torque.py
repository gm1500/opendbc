"""Compatibility and actuator behavior for the Sierra/Silverado tune."""
import unittest

import numpy as np

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.gm.interface import CarInterface
from opendbc.car.gm.values import CAR, GMSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.car.values import PLATFORMS

LongCtrlState = structs.CarControl.Actuators.LongControlState


def interface(candidate=CAR.CHEVROLET_SILVERADO, alpha_long=True):
  cp = CarInterface.get_params(candidate, gen_empty_fingerprint(), [], alpha_long, False, False)
  ci = CarInterface(cp)
  ci.update([])
  return ci


def command(ci, speed, accel, stopping=False, active=True, grade_accel=0., grade_valid=False, cruise_kph=0.):
  ci.CS.out = structs.CarState(vEgo=float(speed), vCruise=float(cruise_kph), standstill=speed == 0.).as_reader()
  cc = structs.CarControl(enabled=active, longActive=active)
  cc.actuators.accel = float(accel)
  cc.actuators.longControlState = LongCtrlState.stopping if stopping else LongCtrlState.pid
  cc.gradeCompensation.accel = float(grade_accel)
  cc.gradeCompensation.valid = grade_valid
  # Isolate a single transmitted longitudinal sample from message decimation.
  ci.CC.frame = 0
  return ci.apply(cc.as_reader(), 1_000_000_000)[0]


class TestSierraTorque(unittest.TestCase):
  def test_required_calibration_is_local_to_silverado(self):
    ci = interface()
    self.assertEqual(ci.CC.torque_mass, 2586.)
    self.assertAlmostEqual(ci.CC.torque_wheel_radius, .419)
    self.assertAlmostEqual(ci.CP.centerToFront / ci.CP.wheelbase, .75)
    self.assertAlmostEqual(ci.CP.stopAccel, -.37)
    self.assertAlmostEqual(ci.CP.longitudinalActuatorDelay, .5)
    self.assertEqual(ci.CC.params.MAX_TORQUE, 2450.)
    self.assertTrue(ci.CP.safetyConfigs[0].safetyParam & GMSafetyFlags.SILVERADO_TORQUE)
    self.assertTrue(ci.CP.safetyConfigs[0].safetyParam & GMSafetyFlags.LATERAL_ONLY)
    self.assertFalse(ci.CP.autoResumeSng)
    # Do not reintroduce generic mass fields removed by upstream.
    self.assertNotIn('mass', CarParams.schema.fields)

  def test_all_gm_platforms_initialize_without_optional_mass(self):
    for candidate in CAR:
      for alpha_long in (False, True):
        with self.subTest(candidate=candidate, alpha_long=alpha_long):
          ci = interface(candidate, alpha_long)
          command(ci, 12., 0., active=False)
          self.assertEqual(bool(ci.CP.safetyConfigs[0].safetyParam & GMSafetyFlags.SILVERADO_TORQUE),
                           candidate == CAR.CHEVROLET_SILVERADO and ci.CP.openpilotLongitudinalControl)
          self.assertEqual(bool(ci.CP.safetyConfigs[0].safetyParam & GMSafetyFlags.LATERAL_ONLY),
                           candidate == CAR.CHEVROLET_SILVERADO and ci.CP.openpilotLongitudinalControl)
          if candidate != CAR.CHEVROLET_SILVERADO:
            self.assertIsNone(candidate.config.specs.mass)
            self.assertIsNone(candidate.config.specs.wheelRadius)
            self.assertIsNone(candidate.config.specs.dragArea)
            self.assertFalse(hasattr(ci.CC, 'torque_mass'))
            self.assertFalse(ci.CP.safetyConfigs[0].safetyParam & GMSafetyFlags.SILVERADO_TORQUE)

  def test_live_torque_scaling_is_silverado_only(self):
    for candidate in (CAR.CHEVROLET_SILVERADO, CAR.CHEVROLET_BOLT_EUV, CAR.GMC_ACADIA):
      with self.subTest(candidate=candidate):
        ci = interface(candidate)
        forward = ci.torque_from_lateral_accel()
        inverse = ci.lateral_accel_from_torque()
        params = CarParams.LateralTorqueTuning.new_message(latAccelFactor=ci.CP.lateralTuning.torque.latAccelFactor)
        base = forward(0.5, params)
        params.latAccelFactor *= 2
        expected = base / 2 if candidate == CAR.CHEVROLET_SILVERADO else base
        self.assertAlmostEqual(forward(0.5, params), expected)
        self.assertAlmostEqual(inverse(expected, params), 0.5)

  def test_sierra_integral_gain_preserves_city_ramp_and_highway_authority(self):
    tuning = interface().CP.longitudinalTuning
    np.testing.assert_allclose(list(tuning.kiBP), [2., 5., 10., 40. / 3.6, 60. / 3.6, 25.], rtol=1e-6)
    # Keep the city interpolation and taper the highway gain for actuator-delay margin.
    for speed_kph, expected in ((5., .2), (18., .02), (30., .01), (36., .005), (40., .05), (60., .05), (75., .035), (90., .02), (120., .02)):
      with self.subTest(speed_kph=speed_kph):
        self.assertAlmostEqual(np.interp(speed_kph / 3.6, tuning.kiBP, tuning.kiV), expected, places=6)

  def test_non_sierra_and_stock_longitudinal_gains_remain_unchanged(self):
    for candidate in CAR:
      for alpha_long in (False, True):
        cp = CarInterface.get_params(candidate, gen_empty_fingerprint(), [], alpha_long, False, False)
        if candidate == CAR.CHEVROLET_SILVERADO and cp.openpilotLongitudinalControl:
          continue
        with self.subTest(candidate=candidate, alpha_long=alpha_long):
          self.assertEqual(list(cp.longitudinalTuning.kiBP), [5., 35.])
          expected = [2., 1.5] if cp.networkLocation == CarParams.NetworkLocation.fwdCamera else [2.4, 1.5]
          np.testing.assert_allclose(list(cp.longitudinalTuning.kiV), expected, rtol=1e-6)

  def test_other_brands_still_use_upstream_parameter_contract(self):
    for platform, platform_enum in PLATFORMS.items():
      if platform_enum in CAR:
        continue
      with self.subTest(platform=platform):
        cp = interfaces[platform].get_non_essential_params(platform)
        self.assertGreater(cp.wheelbase, 0.)
        self.assertGreater(cp.rotationalInertiaPerMass, 0.)
        self.assertNotIn('mass', cp.schema.fields)

  def test_minus_100_nm_coast_and_friction_handoff(self):
    ci = interface()
    speed = 40. / 3.6
    ci.CS.out = structs.CarState(vEgo=speed).as_reader()
    road_load = ci.CC.accel_to_torque(0., ci.CS)
    accel_for_coast = (-100. - road_load) / (ci.CC.torque_mass * ci.CC.torque_wheel_radius)
    coast = command(ci, speed, accel_for_coast)
    self.assertEqual(coast.gas, -100.)
    self.assertEqual(coast.brake, 0.)
    braking = command(ci, speed, -1.)
    self.assertGreater(braking.brake, 0.)
    self.assertEqual(braking.gas, ci.CC.params.BRAKE_TORQUE)

  def test_coast_allowance_fades_only_with_overspeed(self):
    ci = interface()
    for overspeed_kph, expected in ((-1., 100.), (0., 100.), (.25, 75.), (.5, 50.), (.75, 25.), (1., 0.), (3., 0.)):
      with self.subTest(overspeed_kph=overspeed_kph):
        ci.CS.out = structs.CarState(vEgo=(72. + overspeed_kph) / 3.6, vCruise=72.).as_reader()
        self.assertAlmostEqual(ci.CC.get_coast_torque_offset(ci.CS), expected, delta=.001)

  def test_coast_allowance_ignores_invalid_set_and_cluster_speed(self):
    ci = interface()
    for cruise_kph in (0., -1., 255., 300., float('nan'), float('inf'), -float('inf')):
      with self.subTest(cruise_kph=cruise_kph):
        ci.CS.out = structs.CarState(vEgo=20., vCruise=cruise_kph).as_reader()
        self.assertEqual(ci.CC.get_coast_torque_offset(ci.CS), 100.)
    # The wheel-speed/actual-SET pair owns this comparison; dashboard offsets do not.
    ci.CS.out = structs.CarState(vEgo=19., vEgoCluster=21., vCruise=72., vCruiseCluster=65.).as_reader()
    self.assertEqual(ci.CC.get_coast_torque_offset(ci.CS), 100.)
    ci.CS.out = structs.CarState(vEgo=21., vEgoCluster=19., vCruise=72., vCruiseCluster=80.).as_reader()
    self.assertEqual(ci.CC.get_coast_torque_offset(ci.CS), 0.)

  def test_coast_allocation_preserves_equivalent_grade_integral_partitions(self):
    ci = interface()
    speed = 121. / 3.6
    # Include positive/negative grade, both force signs, partial overspeed, and below SET.
    for total_accel in (-.4, .2):
      for cruise_kph in (120., 120.5, 122.):
        baseline = command(ci, speed, total_accel, cruise_kph=cruise_kph)
        if total_accel == -.4 and cruise_kph == 120.:
          self.assertEqual((baseline.gas, baseline.brake), (-540., 7.))
        for grade_accel in (-.45, -.2, 0., .2, .45):
          with self.subTest(total_accel=total_accel, cruise_kph=cruise_kph, grade_accel=grade_accel):
            # In particular, +.05 command/-.45 grade must match -.40 command/zero grade.
            split = command(ci, speed, total_accel - grade_accel, grade_accel=grade_accel,
                            grade_valid=True, cruise_kph=cruise_kph)
            self.assertEqual((split.gas, split.brake), (baseline.gas, baseline.brake))

  def test_overspeed_friction_crossover_is_bounded_and_monotonic(self):
    ci = interface()
    for speed in (60. / 3.6, 120. / 3.6):
      with self.subTest(speed=speed):
        ci.CS.out = structs.CarState(vEgo=speed).as_reader()
        road_load = ci.CC.accel_to_torque(0., ci.CS)
        accel = (-80. - road_load) / (ci.CC.torque_mass * ci.CC.torque_wheel_radius)
        ci.CC.apply_brake = 0
        baseline = command(ci, speed, accel)
        self.assertEqual((baseline.gas, baseline.brake), (-80., 0.))
        brakes = []
        for overspeed_kph in np.linspace(0., 1.1, 45):
          out = command(ci, speed, accel, cruise_kph=speed * 3.6 - overspeed_kph)
          brakes.append(out.brake)
          self.assertGreaterEqual(out.gas, ci.CC.params.MIN_TORQUE)
          self.assertLessEqual(out.gas, 0.)
        self.assertEqual(brakes[0], 0.)
        self.assertEqual(brakes[-1], 7.)
        self.assertTrue(all(0. <= delta <= 2. for delta in np.diff(brakes)))
        # Quantization and the existing one-unit entry guard may produce a two-unit first step.

  def test_set_speed_keeps_positive_torque_and_strong_braking_unchanged(self):
    ci = interface()
    speed = 60. / 3.6
    ci.CS.out = structs.CarState(vEgo=speed).as_reader()
    road_load = ci.CC.accel_to_torque(0., ci.CS)
    # A negative acceleration command can still legitimately request positive torque.
    positive_torque_accel = (25. - road_load) / (ci.CC.torque_mass * ci.CC.torque_wheel_radius)
    for accel in (positive_torque_accel, .5, 3., -1., -5.):
      with self.subTest(accel=accel):
        baseline = command(ci, speed, accel)
        overspeed = command(ci, speed, accel, cruise_kph=59.)
        self.assertEqual((overspeed.gas, overspeed.brake), (baseline.gas, baseline.brake))
        self.assertGreaterEqual(overspeed.gas, ci.CC.params.MIN_TORQUE)
        self.assertLessEqual(overspeed.gas, ci.CC.params.MAX_TORQUE)
        self.assertGreaterEqual(overspeed.brake, 0.)
        self.assertLessEqual(overspeed.brake, ci.CC.params.MAX_BRAKE)

  def test_set_speed_keeps_stopping_and_inactive_commands_unchanged(self):
    ci = interface()
    for stopping, active in ((True, True), (False, False), (True, False)):
      with self.subTest(stopping=stopping, active=active):
        baseline = command(ci, 20., -.37, stopping=stopping, active=active)
        overspeed = command(ci, 20., -.37, stopping=stopping, active=active, cruise_kph=71.)
        self.assertEqual((overspeed.gas, overspeed.brake), (baseline.gas, baseline.brake))

  def test_set_speed_does_not_change_other_gm_actuator_outputs(self):
    for candidate in CAR:
      if candidate == CAR.CHEVROLET_SILVERADO:
        continue
      for alpha_long in (False, True):
        ci = interface(candidate, alpha_long)
        for accel in (-1., -.2, 0., 1.):
          with self.subTest(candidate=candidate, alpha_long=alpha_long, accel=accel):
            baseline = command(ci, 20., accel)
            overspeed = command(ci, 20., accel, cruise_kph=71.)
            self.assertEqual((overspeed.gas, overspeed.brake), (baseline.gas, baseline.brake))

  def test_stopping_and_inactive_commands_remain_bounded(self):
    ci = interface()
    stopping = command(ci, 0., ci.CP.stopAccel, stopping=True)
    self.assertGreater(stopping.brake, 0.)
    self.assertLessEqual(stopping.brake, ci.CC.params.MAX_BRAKE)
    self.assertEqual(stopping.gas, -540.)
    inactive = command(ci, 20., 2., active=False)
    self.assertEqual(inactive.gas, -500.)
    self.assertEqual(inactive.brake, 0.)
    ci.CS.out = structs.CarState(vEgo=0.).as_reader()
    self.assertEqual(ci.CC.accel_to_torque(0., ci.CS), 0.)

  def test_other_gm_actuator_mapping_remains_stock(self):
    for candidate in (CAR.CHEVROLET_BOLT_EUV, CAR.GMC_ACADIA):
      ci = interface(candidate)
      for speed in (0., 2., 20.):
        for accel in (-3., -.5, 0., 1.):
          with self.subTest(candidate=candidate, speed=speed, accel=accel):
            out = command(ci, speed, accel)
            expected_gas = np.interp(accel, ci.CC.params.GAS_LOOKUP_BP, ci.CC.params.GAS_LOOKUP_V)
            expected_brake = round(np.interp(accel, ci.CC.params.BRAKE_LOOKUP_BP, ci.CC.params.BRAKE_LOOKUP_V))
            self.assertAlmostEqual(out.gas, expected_gas, places=3)
            self.assertEqual(out.brake, expected_brake)
