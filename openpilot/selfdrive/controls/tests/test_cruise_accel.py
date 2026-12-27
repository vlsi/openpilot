from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_FORCE_DECEL_MIN, get_cruise_accel


def settled_cruise_accel(v_ego_kph, v_cruise_kph, **kwargs):
  accel = 0.
  for _ in range(int(5. / DT_MDL)):
    accel = get_cruise_accel(v_cruise_kph * CV.KPH_TO_MS, v_ego_kph * CV.KPH_TO_MS, accel, accel, DT_MDL, **kwargs)
  return accel


class TestCruiseAccel(OpenpilotTestCase):
  def test_braking_grows_with_excess_speed(self):
    for excess_kph, expected in ((0, 0.), (7, -0.5), (9.5, -0.675), (12, -0.85), (17, -1.025), (22, -1.2), (60, -1.2)):
      with self.subTest(excess_kph=excess_kph):
        self.assertAlmostEqual(expected, settled_cruise_accel(80, 80 - excess_kph), places=3)

  def test_force_decel_brakes_at_full_limit_near_standstill(self):
    self.assertAlmostEqual(A_FORCE_DECEL_MIN, settled_cruise_accel(6, 0, a_min=A_FORCE_DECEL_MIN), places=3)

  def test_braking_builds_up_within_jerk_limit(self):
    accel = get_cruise_accel(30 * CV.KPH_TO_MS, 10., 0., 0., DT_MDL)
    self.assertAlmostEqual(-1.2 * DT_MDL, accel, places=6)
