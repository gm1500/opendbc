import math
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs, ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.gm import gmcan
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gm.values import CAR, DBC, CanBus, CarControllerParams, CruiseButtons
from opendbc.car.interfaces import CarControllerBase

VisualAlert = structs.CarControl.HUDControl.VisualAlert
NetworkLocation = structs.CarParams.NetworkLocation
LongCtrlState = structs.CarControl.Actuators.LongControlState

# Camera cancels up to 0.1s after brake is pressed, ECM allows 0.5s
CAMERA_CANCEL_DELAY_FRAMES = 10
# Enforce a minimum interval between steering messages to avoid a fault
MIN_STEER_MSG_INTERVAL_MS = 15

# Initial grade compensation is qualified for highway driving only.
GRADE_COMPENSATION_MIN_SPEED = 25.  # m/s
GRADE_COMPENSATION_MAX_ACCEL = 0.5  # m/s^2 (about 5% grade)


def get_sierra_grade_accel(CC, CS):
  """Validate the separate feedforward at the actuation boundary, independent of its estimator."""
  grade = CC.gradeCompensation
  if (not CC.longActive or CC.actuators.longControlState != LongCtrlState.pid or
      not math.isfinite(CS.out.vEgo) or CS.out.vEgo < GRADE_COMPENSATION_MIN_SPEED or
      not grade.valid or not math.isfinite(grade.accel) or abs(grade.accel) > GRADE_COMPENSATION_MAX_ACCEL):
    return 0.
  return grade.accel


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.start_time = 0.
    self.apply_torque_last = 0
    self.apply_gas = 0
    self.apply_brake = 0
    self.last_steer_frame = 0
    self.last_button_frame = 0
    self.cancel_counter = 0

    self.lka_steering_cmd_counter = 0
    self.lka_icon_status_last = (False, False)

    self.params = CarControllerParams(self.CP)
    self.sierra_torque = self.CP.carFingerprint == CAR.CHEVROLET_SILVERADO
    if self.sierra_torque:
      specs = CAR.CHEVROLET_SILVERADO.config.specs
      # 2450 kg nominal curb weight + 136 kg allowance used by the prior tune.
      assert specs.mass is not None and specs.wheelRadius is not None
      self.torque_mass = specs.mass + 136.
      self.torque_wheel_radius = specs.wheelRadius

    self.packer_pt = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])
    self.packer_obj = CANPacker(DBC[self.CP.carFingerprint][Bus.radar])
    self.packer_ch = CANPacker(DBC[self.CP.carFingerprint][Bus.chassis])

  def accel_to_torque(self, accel, CS, grade_accel=0.):
    """Converts desired linear acceleration into ACC torque."""
    # tau = r * (F_linear + F_drag + F_rolling + F_grade)
    # Blend rolling resistance from rest to walking speed; do not add launch torque at rest.
    rolling_force = (self.params.ROLLING_RESISTANCE_COEFFICIENT * self.torque_mass * ACCELERATION_DUE_TO_GRAVITY
                     * np.clip(CS.out.vEgo, 0., 1.))
    road_load_force = self.params.DRAG_FORCE_FACTOR * CS.out.vEgo ** 2 + rolling_force
    return self.torque_wheel_radius * (self.torque_mass * (accel + grade_accel) + road_load_force)

  def get_coast_torque_offset(self, CS):
    """Withdraw coasting above SET without depending on the grade/integral split."""
    speed, set_speed_kph = CS.out.vEgo, CS.out.vCruise
    # vCruise is the planner's actual SET in km/h, not the cluster speed.
    # Zero/unavailable and the 255 km/h uninitialized sentinel keep the existing allowance.
    if not (math.isfinite(speed) and math.isfinite(set_speed_kph) and 0. < set_speed_kph < 255.):
      return self.params.COAST_TORQUE_OFFSET
    overspeed_weight = np.interp(speed - set_speed_kph * CV.KPH_TO_MS,
                                [0., self.params.COAST_OVERSPEED_FADE_KPH * CV.KPH_TO_MS], [0., 1.])
    return self.params.COAST_TORQUE_OFFSET * (1. - overspeed_weight)

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    hud_alert = hud_control.visualAlert
    hud_v_cruise = hud_control.setSpeed
    if hud_v_cruise > 70:
      hud_v_cruise = 0

    # Send CAN commands.
    can_sends = []

    # Steering (Active: 50Hz, inactive: 10Hz)
    steer_step = self.params.STEER_STEP if CC.latActive else self.params.INACTIVE_STEER_STEP

    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      # Also send at 50Hz:
      # - on startup, first few msgs are blocked
      # - until we're in sync with camera so counters align when relay closes, preventing a fault.
      #   openpilot can subtly drift, so this is activated throughout a drive to stay synced
      out_of_sync = self.lka_steering_cmd_counter % 4 != (CS.cam_lka_steering_cmd_counter + 1) % 4
      if CS.loopback_lka_steering_cmd_ts_nanos == 0 or out_of_sync:
        steer_step = self.params.STEER_STEP

    self.lka_steering_cmd_counter += 1 if CS.loopback_lka_steering_cmd_updated else 0

    # Avoid GM EPS faults when transmitting messages too close together: skip this transmit if we
    # received the ASCMLKASteeringCmd loopback confirmation too recently
    last_lka_steer_msg_ms = (now_nanos - CS.loopback_lka_steering_cmd_ts_nanos) * 1e-6
    if (self.frame - self.last_steer_frame) >= steer_step and last_lka_steer_msg_ms > MIN_STEER_MSG_INTERVAL_MS:
      # Initialize ASCMLKASteeringCmd counter using the camera until we get a msg on the bus
      if CS.loopback_lka_steering_cmd_ts_nanos == 0:
        self.lka_steering_cmd_counter = CS.pt_lka_steering_cmd_counter + 1

      if CC.latActive:
        new_torque = int(round(actuators.torque * self.params.STEER_MAX))
        apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)
      else:
        apply_torque = 0

      self.last_steer_frame = self.frame
      self.apply_torque_last = apply_torque
      idx = self.lka_steering_cmd_counter % 4
      can_sends.append(gmcan.create_steering_control(self.packer_pt, CanBus.POWERTRAIN, apply_torque, idx, CC.latActive))

    if self.CP.openpilotLongitudinalControl:
      # Gas/regen, brakes, and UI commands - all at 25Hz
      if self.frame % 4 == 0:
        stopping = actuators.longControlState == LongCtrlState.stopping
        if not CC.longActive:
          # ASCM sends max regen when not enabled
          self.apply_gas = self.params.INACTIVE_REGEN
          self.apply_brake = 0
        else:
          if self.sierra_torque:
            accel = np.clip(actuators.accel, self.params.ACCEL_MIN, self.params.ACCEL_MAX)
            # Grade compensates an external force, not a change to desired vehicle acceleration.
            # Apply it before the shared gas/brake allocation and its existing actuation limits.
            grade_accel = get_sierra_grade_accel(CC, CS)
            torque = self.accel_to_torque(accel, CS, grade_accel)
            if stopping:
              # LongControl resets feedback here; retain the existing final-stop brake calibration.
              torque = self.torque_wheel_radius * (self.torque_mass * accel + self.params.STOPPING_DRAG_FORCE_FACTOR * CS.out.vEgo ** 2)
            # Use the same force balance for gas and brakes to avoid a conflicting crossover.
            brake_threshold = self.params.BRAKE_THRESHOLD
            if self.params.COAST_TORQUE_OFFSET and not stopping:
              # Allow mild coasting above 18 km/h, with the full allowance at 40 km/h.
              # Restore the original crossover as modeled friction demand rises to 0.3 m/s^2.
              speed_weight = np.interp(CS.out.vEgo, [5., 40. * CV.KPH_TO_MS], [0., 1.])
              friction_demand = max((brake_threshold - torque) / (self.torque_wheel_radius * self.torque_mass), 0.)
              brake_weight = np.interp(friction_demand, [0.1, 0.3], [1., 0.])
              brake_threshold -= self.get_coast_torque_offset(CS) * speed_weight * brake_weight
            brake_accel = min((torque - brake_threshold) / (self.torque_wheel_radius * self.torque_mass), 0)

            brake = np.interp(brake_accel, self.params.BRAKE_LOOKUP_BP, self.params.BRAKE_LOOKUP_V)
            low_speed_brake = np.interp(brake_accel, self.params.BRAKE_LOOKUP_BP, self.params.BRAKE_LOOKUP_V_LOW_SPEED)
            brake_request = int(round(np.interp(CS.out.vEgo, [2., 4.], [low_speed_brake, brake])))
            # Avoid repeatedly entering friction braking for a single command unit.
            # Keep it once braking has started; larger requests pass immediately.
            if (self.CP.carFingerprint == CAR.CHEVROLET_SILVERADO and CS.out.vEgo >= 5. and not stopping
                and self.apply_brake == 0 and brake_request == 1):
              brake_request = 0
            self.apply_brake = brake_request
            # Match the vehicle's braking torque request while braking or stopping.
            # FIXME: brakes aren't applied immediately when enabling at a stop
            if self.apply_brake > 0 or stopping:
              self.apply_gas = self.params.BRAKE_TORQUE
            else:
              self.apply_gas = int(round(np.clip(torque, self.params.MIN_TORQUE, self.params.MAX_TORQUE)))

          else:
            # Keep the stock acceleration-to-gas/brake mapping for every other GM.
            self.apply_gas = float(np.interp(actuators.accel, self.params.GAS_LOOKUP_BP, self.params.GAS_LOOKUP_V))
            self.apply_brake = int(round(np.interp(actuators.accel, self.params.BRAKE_LOOKUP_BP, self.params.BRAKE_LOOKUP_V)))
            # Don't allow any gas above inactive regen while stopping
            # FIXME: brakes aren't applied immediately when enabling at a stop
            if stopping:
              self.apply_gas = self.params.INACTIVE_REGEN

        idx = (self.frame // 4) % 4

        at_full_stop = CC.longActive and CS.out.standstill
        near_stop = CC.longActive and (abs(CS.out.vEgo) < self.params.NEAR_STOP_BRAKE_PHASE)
        friction_brake_bus = CanBus.CHASSIS
        # GM Camera exceptions
        # TODO: can we always check the longControlState?
        if self.CP.networkLocation == NetworkLocation.fwdCamera:
          at_full_stop = at_full_stop and stopping
          friction_brake_bus = CanBus.POWERTRAIN

        # GasRegenCmdActive needs to be 1 to avoid cruise faults. It describes the ACC state, not actuation
        can_sends.append(gmcan.create_gas_regen_command(self.packer_pt, CanBus.POWERTRAIN, self.apply_gas, idx, CC.enabled, at_full_stop))
        can_sends.append(gmcan.create_friction_brake_command(self.packer_ch, friction_brake_bus, self.apply_brake,
                                                             idx, CC.enabled, near_stop, at_full_stop, self.CP))

        # Send dashboard UI commands (ACC status)
        send_fcw = hud_alert == VisualAlert.fcw
        can_sends.append(gmcan.create_acc_dashboard_command(self.packer_pt, CanBus.POWERTRAIN, CC.enabled,
                                                            hud_v_cruise * CV.MS_TO_KPH, hud_control, send_fcw))

      # Radar needs to know current speed and yaw rate (50hz),
      # and that ADAS is alive (10hz)
      if not self.CP.radarUnavailable:
        tt = self.frame * DT_CTRL
        time_and_headlights_step = 10
        if self.frame % time_and_headlights_step == 0:
          idx = (self.frame // time_and_headlights_step) % 4
          can_sends.append(gmcan.create_adas_time_status(CanBus.OBSTACLE, int((tt - self.start_time) * 60), idx))
          can_sends.append(gmcan.create_adas_headlights_status(self.packer_obj, CanBus.OBSTACLE))

        speed_and_accelerometer_step = 2
        if self.frame % speed_and_accelerometer_step == 0:
          idx = (self.frame // speed_and_accelerometer_step) % 4
          can_sends.append(gmcan.create_adas_steering_status(CanBus.OBSTACLE, idx))
          can_sends.append(gmcan.create_adas_accelerometer_speed_status(CanBus.OBSTACLE, abs(CS.out.vEgo), idx))

      if self.CP.networkLocation == NetworkLocation.gateway and self.frame % self.params.ADAS_KEEPALIVE_STEP == 0:
        can_sends += gmcan.create_adas_keepalive(CanBus.POWERTRAIN)

    else:
      # While car is braking, cancel button causes ECM to enter a soft disable state with a fault status.
      # A delayed cancellation allows camera to cancel and avoids a fault when user depresses brake quickly
      self.cancel_counter = self.cancel_counter + 1 if CC.cruiseControl.cancel else 0

      # Stock longitudinal, integrated at camera
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.04:
        if self.cancel_counter > CAMERA_CANCEL_DELAY_FRAMES:
          self.last_button_frame = self.frame
          can_sends.append(gmcan.create_buttons(self.packer_pt, CanBus.CAMERA, CS.buttons_counter, CruiseButtons.CANCEL))

    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      # Silence "Take Steering" alert sent by camera, forward PSCMStatus with HandsOffSWlDetectionStatus=1
      if self.frame % 10 == 0:
        can_sends.append(gmcan.create_pscm_status(self.packer_pt, CanBus.CAMERA, CS.pscm_status))

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.gas = self.apply_gas
    new_actuators.brake = self.apply_brake

    self.frame += 1
    return new_actuators, can_sends
