import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gm.interface import CarInterface
from opendbc.car.gm.values import CAR


# Raw bus fixtures, independent of the DBC packer's signal scaling.
ECM_111_KPH = bytes.fromhex("1bc0000000000000")
ECM_ZERO = bytes(8)
ECM_STATUS_ONE = bytes.fromhex("9bc0000000000000")
ECM_UNAVAILABLE = bytes.fromhex("7fff000000000000")


class GMHarness:
  def __init__(self, candidate=CAR.CHEVROLET_SILVERADO):
    params = CarInterface.get_params(candidate, gen_empty_fingerprint(), [], True, False, False)
    self.interface = CarInterface(params)
    self.interface.CS.update(self.interface.can_parsers)  # register the signals read by CarState
    self.packers = {bus: CANPacker(cp.dbc_name) for bus, cp in self.interface.can_parsers.items()}
    self.now_nanos = 1_000_000_000

  def tick(self, wheel_kph=110., ecm=None, elapsed=.01):
    self.now_nanos += round(elapsed * 1e9)
    messages = []
    for bus, parser in self.interface.can_parsers.items():
      for state in parser.message_states.values():
        if state.name == "ECMVehicleSpeed":
          continue
        values = {}
        if state.name == "EBCMWheelSpdFront":
          values = {"FLWheelSpd": wheel_kph, "FRWheelSpd": wheel_kph}
        elif state.name == "EBCMWheelSpdRear":
          values = {"RLWheelSpd": wheel_kph, "RRWheelSpd": wheel_kph}
        messages.append(self.packers[bus].make_can_msg(state.name, parser.bus, values))
    if ecm is not None:
      messages.append((1001, ecm, 0))
    return self.interface.update([(self.now_nanos, messages)])


class TestECMDisplaySpeed(unittest.TestCase):
  def test_native_speed_decoding(self):
    h = GMHarness()
    cs = h.tick(ecm=ECM_111_KPH)
    self.assertAlmostEqual(cs.vEgoCluster * CV.MS_TO_KPH, 110.5, places=5)
    self.assertEqual(round(cs.vEgoCluster * CV.MS_TO_KPH), 111)
    self.assertAlmostEqual(cs.vEgoRaw * CV.MS_TO_KPH, 110., delta=.016)
    self.assertTrue(cs.canValid)

    signals = h.interface.can_parsers[Bus.pt].vl["ECMVehicleSpeed"]
    self.assertEqual(signals["VehicleSpeedKph"], 111.)
    self.assertEqual(signals["VehicleSpeedStatus"], 0)
    self.assertEqual(signals["VehicleSpeedSource"], 0)
    # Existing aliases remain compatible with their previous DBC definitions.
    self.assertAlmostEqual(signals["VehicleSpeed"], 71.04)

  def test_missing_ecm_does_not_fault_controls(self):
    h = GMHarness()
    for _ in range(120):
      cs = h.tick()
      self.assertTrue(cs.canValid)
      self.assertFalse(cs.canTimeout)
      self.assertAlmostEqual(cs.vEgoCluster * CV.MS_TO_KPH, cs.vEgo * CV.MS_TO_KPH, delta=.50001)

  def test_stale_speed_falls_back_and_recovers(self):
    h = GMHarness()
    h.tick(ecm=ECM_111_KPH)
    cs = h.tick(elapsed=.5)
    self.assertAlmostEqual(cs.vEgoCluster * CV.MS_TO_KPH, 110.5, places=5)
    cs = h.tick(wheel_kph=50., elapsed=.001)
    self.assertAlmostEqual(cs.vEgoCluster * CV.MS_TO_KPH, cs.vEgo * CV.MS_TO_KPH, delta=.50001)
    self.assertTrue(cs.canValid)
    self.assertFalse(cs.canTimeout)
    cs = h.tick(ecm=ECM_111_KPH)
    self.assertAlmostEqual(cs.vEgoCluster * CV.MS_TO_KPH, 110.5, places=5)

  def test_status_and_unavailable_speed_fall_back(self):
    for payload in (ECM_STATUS_ONE, ECM_UNAVAILABLE):
      with self.subTest(payload=payload.hex()):
        h = GMHarness()
        h.tick(ecm=ECM_111_KPH)
        cs = h.tick(wheel_kph=50., ecm=payload)
        self.assertAlmostEqual(cs.vEgoCluster * CV.MS_TO_KPH, cs.vEgo * CV.MS_TO_KPH, delta=.50001)
        self.assertTrue(cs.canValid)
        cs = h.tick(ecm=ECM_111_KPH)
        self.assertAlmostEqual(cs.vEgoCluster * CV.MS_TO_KPH, 110.5, places=5)

  def test_zero_is_a_valid_speed(self):
    h = GMHarness()
    h.tick(ecm=ECM_111_KPH)
    cs = h.tick(wheel_kph=2., ecm=ECM_ZERO)
    self.assertAlmostEqual(cs.vEgoCluster * CV.MS_TO_KPH, .5, places=5)
    self.assertGreater(cs.vEgo, 0.)
    self.assertEqual(h.interface.can_parsers[Bus.pt].vl["ECMVehicleSpeed"]["VehicleSpeedKph"], 0.)
    for _ in range(120):
      cs = h.tick(wheel_kph=0., ecm=ECM_ZERO)
    self.assertEqual(cs.vEgoCluster, 0.)

  def test_ecm_source_bit_is_separate_from_speed(self):
    h = GMHarness()
    payload = bytes.fromhex("1bc0800000000000")
    cs = h.tick(ecm=payload)
    self.assertAlmostEqual(cs.vEgoCluster * CV.MS_TO_KPH, 110.5, places=5)
    self.assertEqual(h.interface.can_parsers[Bus.pt].vl["ECMVehicleSpeed"]["VehicleSpeedSource"], 1)

  def test_nonfinite_or_negative_decoded_speed_falls_back(self):
    for value in (float('nan'), float('inf'), -1.):
      with self.subTest(value=value):
        h = GMHarness()
        h.tick(ecm=ECM_111_KPH)
        # These cannot occur in a correctly decoded unsigned CAN field, but
        # should never reach the display if the parser supplies a bad value.
        h.interface.can_parsers[Bus.pt].vl["ECMVehicleSpeed"]["VehicleSpeedKph"] = value
        cs = h.tick(wheel_kph=50.)
        self.assertAlmostEqual(cs.vEgoCluster * CV.MS_TO_KPH, cs.vEgo * CV.MS_TO_KPH, delta=.50001)

  def test_other_gm_platform_keeps_wheel_display(self):
    with_ecm = GMHarness(CAR.CHEVROLET_EQUINOX)
    without_ecm = GMHarness(CAR.CHEVROLET_EQUINOX)
    self.assertNotIn(1001, with_ecm.interface.can_parsers[Bus.pt].addresses)
    for speed in (20., 30., 50., 40., 0.):
      actual = with_ecm.tick(wheel_kph=speed, ecm=ECM_111_KPH)
      expected = without_ecm.tick(wheel_kph=speed)
      self.assertEqual(actual.to_dict(), expected.to_dict())

  def test_ecm_jitter_does_not_flicker_the_display(self):
    h = GMHarness()
    h.tick(ecm=ECM_111_KPH)
    # Without hysteresis these raw values repeatedly round to 110 and 111.
    displayed = []
    for speed in (110.4375, 110.5625) * 30:
      payload = round(speed * 64).to_bytes(2, "big") + bytes(6)
      cs = h.tick(ecm=payload, elapsed=.1)
      displayed.append(round(cs.vEgoCluster * CV.MS_TO_KPH))
    self.assertEqual(len(set(displayed)), 1)

  def test_display_tracks_real_acceleration_and_braking(self):
    h = GMHarness()
    for speeds in ((60., 65., 70., 75.), (70., 65., 60., 55.)):
      previous = h.interface.CS.out.vEgoCluster * CV.MS_TO_KPH
      for speed in speeds:
        payload = round(speed * 64).to_bytes(2, "big") + bytes(6)
        cs = h.tick(wheel_kph=speed, ecm=payload, elapsed=.1)
        displayed = cs.vEgoCluster * CV.MS_TO_KPH
        self.assertAlmostEqual(displayed, speed, delta=.50001)
        self.assertGreater((displayed - previous) * (speed - previous), 0.)
        previous = displayed

  def test_control_state_and_actuation_are_unchanged(self):
    with_ecm, without_ecm = GMHarness(), GMHarness()
    control = structs.CarControl(enabled=True, longActive=True, latActive=True)
    control.actuators.accel = .5
    control.actuators.torque = .1
    control.actuators.longControlState = structs.CarControl.Actuators.LongControlState.pid
    control = control.as_reader()
    for speed in (20., 30., 50., 40., 0.):
      for _ in range(10):
        actual = with_ecm.tick(wheel_kph=speed, ecm=ECM_111_KPH).to_dict()
        expected = without_ecm.tick(wheel_kph=speed).to_dict()
        actual.pop('vEgoCluster')
        expected.pop('vEgoCluster')
        self.assertEqual(actual, expected)
        actual_actuators, actual_can = with_ecm.interface.apply(control, with_ecm.now_nanos)
        expected_actuators, expected_can = without_ecm.interface.apply(control, without_ecm.now_nanos)
        self.assertEqual(actual_actuators.to_dict(), expected_actuators.to_dict())
        self.assertEqual(actual_can, expected_can)


if __name__ == "__main__":
  unittest.main()
