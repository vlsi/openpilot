import numpy as np

from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.realtime import DT_MDL

# The radar keeps its own time gap, not the distance the driver selected, so its soft braking is left out:
# a request of -0.5 m/s^2 sets no limit, one of -1.0 m/s^2 or harder applies in full
REQUEST_BP = [ACCEL_MIN, -1.0, -0.5]
ACCEL_LIMIT_VALS = [ACCEL_MIN, -1.0, ACCEL_MAX]
J_BRAKE = 2.5  # m/s^3
J_RELEASE = 1.0  # m/s^3


class StockAccBrake:
  """Upper limit on the planned acceleration, in m/s^2, from the braking the stock ACC radar requests.

  The limit can only lower the planned acceleration. Without a request it rises to ACCEL_MAX at J_RELEASE.
  """
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.accel_limit = ACCEL_MAX

  def reset(self):
    self.accel_limit = ACCEL_MAX

  def update(self, brake_request, a_target_prev):
    target = np.interp(brake_request, REQUEST_BP, ACCEL_LIMIT_VALS)
    self.accel_limit = float(np.clip(target, min(self.accel_limit, a_target_prev) - J_BRAKE * self.dt, self.accel_limit + J_RELEASE * self.dt))
    return self.accel_limit
