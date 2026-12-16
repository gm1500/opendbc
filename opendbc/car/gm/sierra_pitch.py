"""Sierra pitch comparison. No actuator, integral or persistent state access."""
import math
from collections.abc import Sequence

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY


class SierraPitch:
  # Calibrated for a single mount using the car-frame NED pitch signal.
  # This offset is in m/s^2, not radians or the raw IMU observation offset.
  OFFSET = 0.25
  FILTER_TAU = 0.5
  MIN_SPEED = 25.0
  MAX_ACCEL = 0.5
  SLEW_RATE = 0.1
  BLEND_TIME = 5.0

  def __init__(self, dt: float):
    self.alpha = dt / (self.FILTER_TAU + dt)
    self.step = dt * self.SLEW_RATE
    self.blend_step = dt / self.BLEND_TIME
    self.reset()

  def reset(self):
    self.filtered: float | None = None
    self.limited = 0.0
    self.weight = 0.0
    self.correction = 0.0

  def update(self, orientation: Sequence[float], speed: float, *, qualified: bool) -> float | None:
    """Return only a hypothetical load in m/s^2. Positive is uphill."""
    if (not qualified or not math.isfinite(speed) or speed < self.MIN_SPEED or len(orientation) != 3 or
        not all(math.isfinite(x) for x in orientation) or abs(orientation[1]) > 0.2):
      self.reset()
      return None

    observed = ACCELERATION_DUE_TO_GRAVITY * math.sin(orientation[1])
    if self.filtered is None:
      self.filtered = observed
    else:
      self.filtered += self.alpha * (observed - self.filtered)

    # Bound the calibrated load, then mirror the Sierra reference blend and
    # both slew limits without touching the live controller's integrator.
    target = max(-self.MAX_ACCEL, min(self.MAX_ACCEL, self.filtered - self.OFFSET))
    self.limited += max(-self.step, min(self.step, target - self.limited))
    self.weight = min(1.0, self.weight + self.blend_step)
    self.correction += max(-self.step, min(self.step, self.weight * self.limited - self.correction))
    return self.correction
